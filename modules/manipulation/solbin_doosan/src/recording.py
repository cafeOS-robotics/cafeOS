"""Synchronized camera recording and compact OMX-style motion report."""
from datetime import datetime
from io import BytesIO
from pathlib import Path
import csv
import json
import math
import re
import sys
import threading
import time
from urllib.parse import quote

import cv2
import numpy as np

ROOT=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(ROOT/'dependencies/report'))
try:
    import xlsxwriter
except ImportError:
    xlsxwriter=None

HEADERS=['경과 시간 (초)',*[f'J{i} (°)' for i in range(1,7)],'그리퍼 전류 (mA)','영상 시간 (초)']
COLORS=['#187485','#A74F28','#62539B','#387949','#B84E75','#596C82']


DATE_FOLDER = r'(?:[1-9]|1[0-2])월 (?:[1-9]|[12]\d|3[01])일'
SESSION_FOLDER = r'[1-9]\d*번\((?:[0-9]|1[0-9]|2[0-3])시 (?:[0-9]|[1-5][0-9])분\)'
LEGACY_SESSION = r'act_\d{8}_\d{6}_\d{6}'


def allocate_session_directory(root, started):
    day = Path(root)/f'{started.month}월 {started.day}일'
    day.mkdir(parents=True,exist_ok=True)
    numbers = [int(entry.name.split('번',1)[0]) for entry in day.iterdir()
               if entry.is_dir() and re.fullmatch(SESSION_FOLDER,entry.name)]
    number = max(numbers,default=0)+1
    directory = day/f'{number}번({started.hour}시 {started.minute}분)'
    directory.mkdir()
    return directory


def find_recording_directory(root, session):
    root=Path(root)
    if re.fullmatch(f'{DATE_FOLDER}/{SESSION_FOLDER}',session):
        return root/session
    if re.fullmatch(LEGACY_SESSION,session):
        direct=root/session
        if direct.is_dir():
            return direct
        try:
            started=datetime.strptime(session,'act_%Y%m%d_%H%M%S_%f')
        except ValueError:
            return None
        day=root/f'{started.month}월 {started.day}일'
        for metadata in day.glob('*/metadata.json'):
            try:
                if json.loads(metadata.read_text(encoding='utf-8')).get('legacy_session_id')==session:
                    return metadata.parent
            except (OSError,ValueError):
                continue
    return None


class ActionRecorder:
    def __init__(self,root,snapshot):
        self.root=Path(root)
        self.snapshot=snapshot
        self.lock=threading.RLock()
        self.stop_event=threading.Event()
        self.thread=None
        self.directory=None
        self.started=0.0
        self.state='idle'
        self.error=None
        self.frames=0
        self.samples=0
        self.fps=0
        self.duration=0.0
        self.last_frame=None

    def accept_frame(self,frame,received):
        # OpenCV's capture loop owns each frame. The recorder uses the newest
        # frame rather than allowing a slow encoder to queue vision data.
        with self.lock:
            self.last_frame=(received,frame)

    def status(self):
        with self.lock:
            elapsed=time.monotonic()-self.started if self.state=='recording' else self.duration
            name=self.directory.relative_to(self.root).as_posix() if self.directory else None
            files={}
            if self.directory and self.state in ('done','error'):
                files={key:f'/recordings/{quote(name)}/{filename}' for key,filename in
                       [('replay','report.html'),('report','report.xlsx'),('video','top.mp4'),('csv','samples.csv')]
                       if (self.directory/filename).is_file()}
            return {'state':self.state,'elapsed':round(elapsed,1),'session':name,'frames':self.frames,
                    'samples':self.samples,'fps':self.fps,'error':self.error,'files':files}

    def start(self,fps):
        with self.lock:
            if self.state in ('recording','finalizing'):
                raise RuntimeError('기존 행동 녹화가 진행 중입니다.')
            if xlsxwriter is None:
                raise RuntimeError('xlsxwriter 보고서 라이브러리 설치 필요')
            if not self.last_frame or time.monotonic()-self.last_frame[0]>1:
                raise RuntimeError('카메라 연결 후 행동 녹화를 시작하세요.')
            frame=self.last_frame[1]
            height,width=frame.shape[:2]
            rate=max(1,min(90,int(round(fps or 30))))
            started_at=datetime.now().astimezone()
            directory=allocate_session_directory(self.root,started_at)
            writer=cv2.VideoWriter(str(directory/'top.mp4'),cv2.VideoWriter_fourcc(*'avc1'),rate,(width,height))
            if not writer.isOpened():
                writer.release()
                directory.rmdir() if not list(directory.iterdir()) else None
                raise RuntimeError('MP4 비디오 인코더 초기화 실패')
            self.directory=directory
            self.started=time.monotonic()
            self.started_at=started_at.isoformat(timespec='seconds')
            self.stop_event.clear()
            self.state='recording';self.error=None
            self.frames=self.samples=0;self.duration=0.0;self.fps=rate
            self.thread=threading.Thread(target=self._run,args=(writer,width,height),daemon=True)
            self.thread.start()
            return self.status()

    def stop(self):
        with self.lock:
            if self.state=='recording':
                self.duration=time.monotonic()-self.started
                self.state='finalizing'
                self.stop_event.set()
            return self.status()

    def close(self):
        self.stop()
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=10)

    def _run(self,writer,width,height):
        rows=[];preview=None;missing_frames=0;repeated_frames=0;last_received=None
        next_sample=0
        try:
            with (self.directory/'samples.csv').open('w',encoding='utf-8-sig',newline='') as stream:
                csv_writer=csv.writer(stream);csv_writer.writerow(HEADERS)
                while not self.stop_event.is_set():
                    elapsed=time.monotonic()-self.started
                    if elapsed>=next_sample:
                        snapshot=self.snapshot()
                        angles=snapshot['joints_deg']
                        current=snapshot['gripper_current_ma']
                        row=[float(next_sample),*angles,current,round(self.frames/self.fps,3)]
                        rows.append(row);csv_writer.writerow(row);stream.flush()
                        with self.lock:self.samples=len(rows)
                        # Do not fabricate samples for whole seconds missed by the OS.
                        next_sample=math.floor(elapsed)+1
                    if elapsed>=self.frames/self.fps:
                        with self.lock:latest=self.last_frame
                        if latest and time.monotonic()-latest[0]<=1:
                            received,frame=latest
                            if received==last_received:repeated_frames+=1
                            last_received=received
                            if frame.shape[:2]!=(height,width):frame=cv2.resize(frame,(width,height))
                            if preview is None:preview=frame.copy()
                        else:
                            frame=np.zeros((height,width,3),dtype=np.uint8)
                            cv2.putText(frame,'NO CAMERA SIGNAL',(15,height//2),cv2.FONT_HERSHEY_SIMPLEX,.6,(255,255,255),1)
                            missing_frames+=1
                        writer.write(frame)
                        with self.lock:self.frames+=1
                    delay=min(next_sample,self.frames/self.fps)-(time.monotonic()-self.started)
                    self.stop_event.wait(max(0,min(delay,.05)))
        except Exception as error:
            with self.lock:self.error=str(error)
        finally:
            writer.release()
            with self.lock:
                if self.state=='recording':
                    self.duration=time.monotonic()-self.started
                    self.state='finalizing'
            try:
                self.export(rows,preview,missing_frames,repeated_frames)
            except Exception as error:
                with self.lock:self.error=str(error)
            with self.lock:self.state='error' if self.error else 'done'

    def export(self,rows,preview,missing_frames,repeated_frames):
        info={'started':self.started_at,'duration_seconds':self.duration,'fps':self.fps,
              'frames':self.frames,'samples':len(rows),'missing_video_frames':missing_frames,
              'repeated_video_frames':repeated_frames,'error':self.error}
        (self.directory/'metadata.json').write_text(json.dumps(info,ensure_ascii=False,indent=2),encoding='utf-8')
        self.write_replay(rows,info)
        output=self.directory/'report.tmp.xlsx'
        try:
            with xlsxwriter.Workbook(output,{'strings_to_formulas':False,'strings_to_urls':False}) as book:
                self._workbook(book,rows,preview,info)
            output.replace(self.directory/'report.xlsx')
        finally:
            output.unlink(missing_ok=True)

    def write_replay(self,rows,info,video_source='top.mp4'):
        template=(ROOT/'src/static/report.html').read_text(encoding='utf-8')
        data=json.dumps({'rows':rows,'info':info},ensure_ascii=False,allow_nan=False)
        page=template.replace('__VIDEO_SOURCE__',video_source).replace('__REPORT_DATA__',data.replace('<','\\u003c'))
        (self.directory/'report.html').write_text(page,encoding='utf-8')

    def _workbook(self,book,rows,preview,info):
        sheet=book.add_worksheet('종합 보고');grid=book.add_worksheet('시간축 데이터')
        navy='#16324F';pale='#E8EFF5';ink='#263747'
        title=book.add_format({'bold':True,'font_size':17,'font_color':navy,'bottom':1})
        header=book.add_format({'bold':True,'bg_color':navy,'font_color':'#FFFFFF','align':'center'})
        section=book.add_format({'bold':True,'bg_color':pale,'font_color':ink})
        number=book.add_format({'num_format':'0.00','align':'center'})
        yellow=book.add_format({'bg_color':'#FFF0C5','bold':True,'num_format':'0','align':'center'})
        note=book.add_format({'font_color':'#596C82','text_wrap':True})
        link=book.add_format({'font_color':'#165A84','underline':True,'bold':True})
        sheet.hide_gridlines(2);sheet.set_zoom(90);sheet.set_column('A:A',2)
        sheet.set_column('B:K',13);sheet.set_column('L:Q',12)
        sheet.merge_range('B2:Q2','E0509 행동 녹화 종합 보고',title)
        sheet.merge_range('B3:K3',self.started_at,note);sheet.merge_range('L3:Q3',f"기록 길이 {self.duration:.1f}초",note)
        sheet.merge_range('B5:D5','탐색 시간 (초)',section);sheet.write('E5',0,yellow)
        sheet.merge_range('G5:K5','노란 셀에 초 단위 시간 입력',note)
        sheet.merge_range('L5:Q5','TOP VIEW CAMERA',section)
        sheet.write_url('L13','external:report.html',link,'영상·그래프 동시 재생')
        sheet.merge_range('L14:Q14',f"{self.fps} FPS · {self.frames}프레임",note)
        if preview is not None:
            ok,jpeg=cv2.imencode('.jpg',preview)
            if ok:
                h,w=preview.shape[:2];scale=min(340/w,125/h)
                sheet.insert_image('L6','top.jpg',{'image_data':BytesIO(jpeg.tobytes()),'x_scale':scale,'y_scale':scale,'url':'external:report.html'})
        grid.write_row(0,0,HEADERS,header);grid.freeze_panes(1,1);grid.set_column('A:I',17)
        for i,row in enumerate(rows,1):
            for j,value in enumerate(row):
                if value is not None:grid.write_number(i,j,float(value),number)
        last=max(2,len(rows)+1)
        sheet.merge_range('B7:D7','관절 / 그리퍼',header);sheet.merge_range('E7:G7','탐색값',header)
        sheet.data_validation('E5',{'validate':'integer','criteria':'between','minimum':0,'maximum':int(rows[-1][0]) if rows else 0,'ignore_blank':False})
        for idx,label in enumerate(HEADERS[1:8],8):
            sheet.merge_range(idx-1,1,idx-1,3,label,section)
            col=chr(ord('B')+idx-8)
            formula=f'=IFERROR(IF(ISBLANK(INDEX(\'시간축 데이터\'!{col}$2:{col}${last},MATCH($E$5,\'시간축 데이터\'!$A$2:$A${last},1))),"",INDEX(\'시간축 데이터\'!{col}$2:{col}${last},MATCH($E$5,\'시간축 데이터\'!$A$2:$A${last},1))),"")'
            sheet.merge_range(idx-1,4,idx-1,6,'',number)
            cached=rows[0][idx-7] if rows else None
            sheet.write_formula(idx-1,4,formula,number,'' if cached is None else cached)
        sheet.merge_range('B16:Q16','빈 값은 실제 응답 또는 관절 데이터 미수신입니다. 시간축 데이터 시트는 초당 1표본입니다.',note)
        if rows:
            grid.write_row('J1',[f'선택 J{i}' for i in range(1,7)])
            grid.write('P1','선택 전류')
            for row_index,row in enumerate(rows,1):
                for index in range(1,8):
                    col=chr(ord('B')+index-1)
                    formula=(f'=IF(AND($A{row_index+1}=LOOKUP(\'종합 보고\'!$E$5,$A$2:$A${last}),'
                             f'ISNUMBER({col}{row_index+1})),{col}{row_index+1},NA())')
                    value=row[index] if row_index==1 and row[index] is not None else '#N/A'
                    grid.write_formula(row_index,index+8,formula,None,value)
            for i in range(7):
                chart=book.add_chart({'type':'column' if i<6 else 'line'})
                series={'name':HEADERS[i+1],'categories':['시간축 데이터',1,0,len(rows),0],
                        'values':['시간축 데이터',1,i+1,len(rows),i+1]}
                if i<6:
                    series.update({'fill':{'color':COLORS[i]},'border':{'none':True},'overlap':100})
                else:
                    series['line']={'color':'#165A84','width':1.5}
                chart.add_series(series)
                selected={'name':'선택 시점','categories':['시간축 데이터',1,0,len(rows),0],
                          'values':['시간축 데이터',1,i+9,len(rows),i+9]}
                if i<6:
                    selected.update({'fill':{'color':'#263747'},'border':{'none':True},'overlap':100})
                else:
                    selected.update({'line':{'none':True},'marker':{'type':'circle','size':7,'fill':{'color':'#263747'},'border':{'color':'#263747'}}})
                chart.add_series(selected)
                chart.set_title({'name':HEADERS[i+1]})
                chart.set_x_axis({'name':'시간 (초)','label_position':'low'})
                chart.set_y_axis({'name':'°' if i<6 else 'mA'})
                chart.show_blanks_as('gap')
                chart.set_legend({'none':True})
                chart.set_size({'width':315 if i<6 else 945,'height':200})
                anchor=['B18','G18','L18','B29','G29','L29','B40'][i]
                sheet.insert_chart(anchor,chart)
        sheet.set_landscape();sheet.fit_to_pages(1,1);sheet.print_area('A1:Q51')
