from PIL import Image, ImageDraw, ImageFont
from pathlib import Path
import json,math

import argparse
parser=argparse.ArgumentParser()
parser.add_argument('capture',type=Path)
parser.add_argument('output',type=Path)
parser.add_argument('--public',action='store_true')
args=parser.parse_args()
ROOT=args.capture
data=json.loads((ROOT/'actual_rects.json').read_text())
actual=Image.open(ROOT/'actual.png').convert('RGB')
advanced=Image.open(ROOT/'settings.png').convert('RGB')
settings=json.loads((ROOT/'settings_rects.json').read_text())['items']
controls=data['items']
replay=Image.open(ROOT/'replay.png').convert('RGB')
replay_items=json.loads((ROOT/'replay_rects.json').read_text())['items']
joint_image=Image.open(ROOT/'joint.png').convert('RGB')
joint_items=json.loads((ROOT/'joint_rects.json').read_text())['items']
FONT='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
BOLD='/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
idx=next((i for i in range(10) if 'KR' in ImageFont.truetype(FONT,20,index=i).getname()[0]),0)
def f(q,b=False):return ImageFont.truetype(BOLD if b else FONT,q,index=idx)
BG='#101722'; PANEL='#182333'; LEFT='#65dec9'; RIGHT='#ffc078'; INK='#e9f1fa'; MUTED='#b8c8d8'
G=390; X=G+28; SW=1125; WIDTH=2*G+SW+56; BOXW=G-42

def wrap(d,s,maxw,size=22,bold=False):
    font=f(size,bold);lines=[];line=''
    for word in s.split(' '):
        n=(line+' '+word).strip()
        if d.textlength(n,font=font)<=maxw:line=n;continue
        if line:lines.append(line)
        line=''
        for char in word:
            if d.textlength(line+char,font=font)>maxw:lines.append(line);line=char
            else:line+=char
    if line:lines.append(line)
    return lines
def rect_for(items,keys):
    if isinstance(keys,str): keys=[keys]
    rects=[items[k] for k in keys]
    x=min(r['x'] for r in rects);y=min(r['y'] for r in rects);r=max(a['x']+a['w'] for a in rects);b=max(a['y']+a['h'] for a in rects)
    return (x,y,r,b)
def arrowhead(d,end,previous,color):
    dx=end[0]-previous[0];dy=end[1]-previous[1];l=math.hypot(dx,dy) or 1;ux,uy=dx/l,dy/l
    back=(end[0]-12*ux,end[1]-12*uy)
    d.polygon([end,(back[0]+5*uy,back[1]-5*ux),(back[0]-5*uy,back[1]+5*ux)],fill=color)
def annotate(name,subtitle,src,items,y0,y1,left,right):
    dummy=ImageDraw.Draw(Image.new('RGB',(2,2)))
    def prep(group):
        out=[]
        for k,title,desc in group:
            r=rect_for(items,k)
            lines=wrap(dummy,desc,BOXW-24,size=19)
            titles=wrap(dummy,title,BOXW-24,size=22,bold=True)
            h=18+len(titles)*27+len(lines)*25+10
            out.append(dict(rect=r,title=titles,lines=lines,height=h))
        return sorted(out,key=lambda q:(q['rect'][1]+q['rect'][3])/2)
    lnotes,rnotes=prep(left),prep(right)
    h=max(y1-y0,sum(n['height']+9 for n in lnotes),sum(n['height']+9 for n in rnotes))+125
    img=Image.new('RGB',(WIDTH,h),BG);d=ImageDraw.Draw(img)
    d.text((34,24),name,font=f(34,True),fill=INK)
    d.text((34,71),subtitle,font=f(20),fill=MUTED)
    crop=src.crop((0,y0,SW,y1))
    py=110+(h-115-(y1-y0))//2
    img.paste(crop,(X,py))
    d.rounded_rectangle((X-2,py-2,X+SW+2,py+y1-y0+2),radius=4,outline='#476176',width=2)
    def place(notes,side,color):
        area_top=110; area_bottom=h-12;gap=9
        # Place cards as near as possible to their targets without collisions.
        cursor=area_top
        for n in notes:
            target=py+(n['rect'][1]+n['rect'][3])/2-y0
            n['pos']=max(cursor,min(target-n['height']/2,area_bottom-n['height']))
            cursor=n['pos']+n['height']+gap
        if notes and cursor-gap>area_bottom:
            notes[-1]['pos']=area_bottom-notes[-1]['height']
            for j in range(len(notes)-2,-1,-1):
                notes[j]['pos']=min(notes[j]['pos'],notes[j+1]['pos']-gap-notes[j]['height'])
        for j,n in enumerate(notes):
            x0=24 if side=='left' else X+SW+42
            x1=x0+BOXW
            rx,ry,rx2,ry2=n['rect']
            r=(X+rx,py+ry-y0,X+rx2,py+ry2-y0)
            d.rounded_rectangle((r[0]-2,r[1]-2,r[2]+2,r[3]+2),radius=5,outline=color,width=2)
            # Diagonal arrow from the outer callout, ending on the exact control border.
            sy=n['pos']+n['height']/2
            start=(x1+2,sy) if side=='left' else (x0-2,sy)
            edge=(r[0]-3,(r[1]+r[3])/2) if side=='left' else (r[2]+3,(r[1]+r[3])/2)
            elbow=(X-16-j%3*5,sy) if side=='left' else (X+SW+16+j%3*5,sy)
            d.line([start,elbow,edge],fill='#101722',width=6,joint='curve')
            d.line([start,elbow,edge],fill=color,width=2,joint='curve')
            arrowhead(d,edge,elbow,color)
        for n in notes:
            x0=24 if side=='left' else X+SW+42;x1=x0+BOXW;y=n['pos']
            d.rounded_rectangle((x0,y,x1,y+n['height']),radius=11,fill=PANEL,outline=color,width=2)
            yy=y+8
            for row in n['title']:
                d.text((x0+12,yy),row,font=f(22,True),fill=color);yy+=27
            for row in n['lines']:
                d.text((x0+12,yy),row,font=f(19),fill=INK);yy+=25
    place(lnotes,'left',LEFT);place(rnotes,'right',RIGHT)
    return img

def redact(image,items,keys):
    d=ImageDraw.Draw(image)
    for key in keys:
        if key not in items:continue
        x,y,r,b=rect_for(items,key)
        d.rectangle((x-1,y-1,r+1,b+1),fill='#1e2530')
        label='현장 정보 비공개'
        if r-x>140 and b-y>=21:
            d.text((x+8,y+3),label,font=f(14),fill=MUTED)
        elif r-x>18:
            d.text((x+3,y), '—',font=f(12),fill=MUTED)

if args.public:
    common=['screen','devices','tcp','joints','robotstate','connectionSummary','recordStatus','recordCurrent',
            'manualPosture','motionStatus','motionFeedback','jointFeedback','gripperStatus','gripperFeedback',
            'planning','collision','gripperGap','gripperId','gripperGapReadout']
    common += [key for key in controls if key.startswith('jointActual') or key.startswith('jointTarget') and key!='jointTargets']
    # Details are closed in the main screenshot; mask their fields only in the expanded screenshot.
    for items in (controls,settings,joint_items):
        grid=items['controlGrid']
        items['localToolNote']={'x':grid['x']+grid['w']/2+10,'y':grid['y']+grid['h']-48,'w':grid['w']/2-22,'h':37}
    redact(actual,controls,common+['localToolNote'])
    redact(advanced,settings,common+['localToolNote','bringupStatus','host','ns'])
    redact(joint_image,joint_items,common+['localToolNote'])

def bounds(items,key):
    x,y,r,b=rect_for(items,key)
    return max(0,math.floor(y)-5),math.ceil(b)+5

def panel(title,subtitle,src,items,crop,left,right):
    if args.public:
        subtitle += ' | 공개용: 현장 정보 비공개'
    return annotate(title,subtitle,src,items,*crop,left,right)

panels=[]
panels.append(panel('01  로봇 연결 · 카메라','현행 웹 UI | 연결 확인 후 장비 상태와 탑뷰를 확인',actual,controls,(0,bounds(controls,'cameraPanel')[1]),
    [('connectionSteps','연결 진행 7단계','Bringup → TCP → ROS → MoveIt → Controller → Servo → Gripper 순서로 준비 상태 확인.'),
     ('cards','장비별 연결 상태','Robot / Gripper / Camera / MoveIt 2 / ROS 2 연결·수신 상태.'),
     ('robotstate','로봇 상태 · 알람','Standby/Moving, 운전 모드 및 마지막 알람 확인.'),
     ('screen','탑뷰 카메라','연결된 카메라의 실시간 RGB 영상. RealSense 기본 848×480 / 60FPS.'),
     ('devices','카메라 선택','탐색된 장치에서 탑뷰 RGB 카메라 선택.'),
     ('scan','탐색','사용 가능한 카메라 목록 새로고침.')],
    [('guide-link','사용 가이드','현재 UI 안내 그림을 새 탭에서 열기.'),
     ('robotConnect','Robot Connection','버튼 한 번으로 기존 Bringup 확인, 로봇·Servo·그리퍼·카메라 연결 준비.'),
     ('SUMMARY','연결 설정 및 관리','IP / Namespace 설정 및 재시작·중지·진단 펼치기.'),
     ('bar','영상 수신 정보','해상도, 실측 FPS, 목표 FPS 표시.'),
     ('camera','연결','선택한 카메라의 영상 수신 시작.'),
     ('camstop','해제','카메라 영상 수신 종료.')]))
if 'download3' in controls:
    panels.append(panel('02  행동 녹화 · 보고서','녹화 완료 화면 | 실제 버튼과 다운로드 링크 위치',actual,controls,bounds(controls,'recordingPanel'),
    [('recordStatus','녹화 진행/완료','경과 시간과 1초 간격 표본 수를 표시.'),
     ('recordCurrent','그리퍼 실측 전류','RS485에서 수신한 최신 mA 값. 미수신은 공란.'),
     ('download0','영상·그래프 동시 재생','영상 재생과 관절 막대·전류 그래프가 같은 시간에 움직이는 보고서.')],
    [('recordStart','녹화 시작','카메라·관절 상태 연결 후 작업 영상과 초당 J1~J6·전류 기록 시작.'),
     ('recordStop','녹화 종료','바탕화면 보고서/월일/순번(시각) 폴더에 자동 저장.'),
     ('download1','Excel 보고서','관절별 세로 막대와 전류 그래프 및 시간축 데이터를 열기.'),
     ('download2','탑뷰 MP4 영상','녹화된 60FPS 영상 다운로드.'),
     ('download3','초당 데이터 CSV','관절 각도·전류·영상 시간의 데이터 파일 다운로드.')]))
else:
    # Recording layout is unchanged after a backend restart; retain the prior
    # completed-session image if no result links are currently displayed.
    panels.append(Image.open(args.output/'E0509_UI_Guide_02.png').convert('RGB'))
panels.append(panel('03  TCP · 연속 키보드 조종','표준 하향 파지 자세에서 키를 누르는 동안 이동',actual,controls,bounds(controls,'controlGrid'),
    [('tcp','TCP Position','플랜지 XYZ 위치(mm) 및 방향 Rx/Ry/Rz(°).'),
     ('joints','Joint State','J1~J6 실측 각도(°), 관절 속도(°/s).'),
     ('controlMode','조종 모드','일반 수동 조종 또는 초기 ±5 mm 시험 선택.'),
     ('armed','키보드 조작 활성화','키 입력 허용. 실물 이동에는 실행 승인도 필요.'),
     ('armMotion','실행 승인','작업 안전 조건과 컨트롤러 준비를 확인하고 실물 실행 승인.'),
     ('disarmMotion','승인 해제','추가 실물 명령 허용을 해제.'),
     ('manualPosture','수동 조종 자세','표준 Home에서 J3/J5 각 90° 진입, 그리퍼 하향 상태 확인.'),
     ('motionFeedback','명령 실행 결과','지시된 이동/계획 결과와 오류 표시.'),
     ('jogInputMode','키보드 좌표계','TCP 이동·회전 또는 J1~J6 관절별 연속 조종 선택.'),
     (['ArrowUp','ArrowDown','ArrowLeft','ArrowRight'],'방향키 ↑ ↓ ← →','Base XY 평면 이동. 여러 방향과 회전 키를 같이 눌러 이동 가능.')],
    [('planOnly','계획 전용','실물을 움직이지 않고 MoveIt 경로 계획만 계산.'),
     ('home','Home · 표준 자세 복귀','검증된 경로로 [0, 0, 90, 0, 90, 0]° 복귀.'),
     ('stop','Cancel · Esc','진행 중 명령 취소 및 실행 승인 해제.'),
     ('motionStatus','실행 승인 상태','승인 여부, 계획 전용, 진행 중인 목표 이동 등 표시.'),
     ('q','Q · 반시계','탑뷰 방향 기준 반시계 회전.'),
     ('e','E · 시계','탑뷰 방향 기준 시계 회전.'),
     ('Control','Ctrl ↓','Z 방향 하강.'),
     (' ','Space ↑','Z 방향 상승.'),
     ('Enter','Enter','팔 정지 상태에서 자세 제한 없이 그리퍼 열기·닫기 전환.'),
     ('jogSpeed','이동 속도','1~100 mm/s 조절. 기본 30 mm/s.'),
     ('gripperGap','닫힘 목표 간격','0은 최대 닫힘. 예: 84mm. 기본 핑거 모델 추정값으로 패드 실측 보정 필요.'),
     ('gripperOpen','Open','팔 정지 및 실행 승인 후 최대 열림.'),
     ('gripperClose','Close','팔 정지 및 실행 승인 후 설정 간격까지 닫기.')]))
panels.append(panel('04  관절별 목표 제어 · 계획','각 관절의 목표 각도 입력 및 MoveIt 계획 결과',actual,controls,(bounds(controls,'jointPanel')[0],bounds(controls,'planningPanel')[1]),
    [('jointTarget0','J1~J6 목표 각도','각 입력 칸에 목표 각도(°)를 입력. 현재 값은 각 칸 위에 표시.'),
     ('jointMoveAll','6축 목표 이동','입력한 6축 목표에 대해 MoveIt으로 계획하고 실행.'),
     ('jointFeedback','관절 이동 결과','현재 각도 입력, 계획 및 실행 상태를 확인.')],
    [('jointCurrent','현재 각도 입력','현재 실측 J1~J6를 목표 입력 칸에 복사.'),
     ('jointHomePreset','표준 Home 입력','[0, 0, 90, 0, 90, 0]°를 목표 칸에 입력.'),
     ('jointMove2','개별·추가 이동','각 관절 옆 이동 버튼. 이동 중 다른 관절 목표를 추가하면 기존 목표와 합쳐 재계획.'),
     ('planning','MoveIt Planning','경로 계산 및 실행 결과 표시.'),
     ('collision','Collision Check','계획 충돌 검사 상태 표시.')]))
panels.append(panel('05  ROBOTIS 그리퍼','RH-P12-RN(A) 연결 설정 및 상태 확인 | 개폐는 Keyboard Control에서 조작',actual,controls,bounds(controls,'gripperPanel'),
    [('gripperId','Device ID','그리퍼 통신 Slave ID.'),
     ('legacyFlange','Legacy serial open','플랜지의 구형 RS485 포트 열기 옵션. 실제 연결 방식에 맞게 사용.'),
     ('gripperBaud','Baud','그리퍼 실제 통신 속도 선택.'),
     ('gripperStatus','실측 응답 데이터','플랜지 설정, 그리퍼 상태 및 레지스터 읽기 결과 표시.')],
    [('checkGripper','Check Gripper','모델 번호 및 위치·전류 등 응답 확인.'),
     ('gripperFeedback','그리퍼 실행 결과','읽기/개폐 성공 여부 또는 오류 표시.')]))
panels.append(panel('06  연결 설정 및 관리','최상단 Robot Connection 아래 설정을 펼친 화면',advanced,settings,bounds(settings,'connection'),
    [('host','IP','실제 로봇 컨트롤러 IP 입력.'),
     ('ns','Namespace','ROS 2 로봇 이름 설정.'),
     ('bringupStatus','Bringup 상태','실행 여부 및 확장 드라이버 준비 확인.'),
     ('restartBringup','Restart Bringup','안전 확인 후 드라이버 재시작.')],
    [('robotConnect','Robot Connection','연결 및 각 구성요소 준비 상태를 순차 확인.'),
     ('stopBringup','Stop Bringup','로봇 정지 및 주변 안전 확인 후 드라이버 정상 종료.'),
     ('disconnect','웹 연결 해제','웹 모니터 연결 해제.'),
     ('check','상세 진단','TCP, ROS 노드·서비스, 주요 장비 상태 조회.')]))
panels.append(panel('07  영상·그래프 동시 재생','완료 보고서의 실제 재생 UI | 시간과 측정값 확인',replay,replay_items,(0,replay.height),
    [('video','탑뷰 영상','영상 재생·일시정지 또는 탐색바 이동. 그래프 세로선이 같은 시간으로 이동.'),
     (['chart0','chart1','chart2'],'J1 · J2 · J3','각 관절의 시간별 각도(°)를 세로 막대형으로 표시.'),
     (['chart3','chart4','chart5'],'J4 · J5 · J6','다른 관절과 같은 영상 시간축을 사용. 그래프 클릭 시 영상 시점으로 이동.')],
    [('links','Excel · CSV','원본 표와 시계열 데이터를 함께 열기.'),
     ('time','선택 시점','현재 영상 위치(초)를 실시간 표시.'),
     ('values','실측 값','해당 영상 시점의 각도 6개와 전류(mA).'),
     ('currentChart','그리퍼 전류 그래프','1초 단위 실측 mA 선 그래프와 현재 시점 표시. 미수신 구간은 공란.')]))
panels.append(panel('08  J1~J6 관절별 동시 키보드 조종','관절별 동시 조종 선택 화면 | 여러 키 입력 및 부분 해제 지원',joint_image,joint_items,(bounds(joint_items,'jogInputMode')[0]-10,bounds(joint_items,'controlGrid')[1]),
    [('jogInputMode','관절별 동시 조종','이 모드에서 숫자 키와 A/S/D/F/G/H로 관절별 속도 제어. 하향 자세 잠금 유지.'),
     (['a','1'],'J1 · A / 1','A는 J1 음의 방향, 1은 양의 방향.'),
     (['s','2'],'J2 · S / 2','S는 J2 음의 방향, 2는 양의 방향.'),
     (['d','3'],'J3 · D / 3','D는 J3 음의 방향, 3은 양의 방향.'),
     ('jogSpeed','속도 및 안전 제한','1~100 mm/s 범위 유지. 여러 축이 함께 움직이면 합산 속도 제한 적용.')],
    [(['f','4'],'J4 · F / 4','F는 J4 음의 방향, 4는 양의 방향.'),
     (['g','5'],'J5 · G / 5','G는 J5 음의 방향, 5는 양의 방향.'),
     (['h','6'],'J6 · H / 6','H는 J6 음의 방향, 6은 양의 방향.'),
     ('Enter','Enter · 그리퍼','팔 정지 상태에서 모든 관절 자세의 그리퍼 열기·닫기 전환.'),
     ('gripperGap','닫힘 목표 간격','0은 최대 닫힘. 실측 보정 전 추정값.'),
     (['gripperOpen','gripperClose'],'Open / Close','최대 열림 / 설정 간격 닫힘.'),
     ('jointKeyGrid','다중 키 입력','예: 1 + 3 + H를 유지하면 J1+, J3+, J6− 동시에 입력. 일부 키를 놓아도 나머지 이동 유지. 모든 키를 놓으면 정지.')]))
args.output.mkdir(parents=True,exist_ok=True)
for i,img in enumerate(panels,1):
    img.save(args.output/f'E0509_UI_Guide_{i:02}.png',optimize=True)
height=sum(p.height for p in panels)+20*(len(panels)-1)
combined=Image.new('RGB',(WIDTH,height),BG)
y=0
for img in panels:
    combined.paste(img,(0,y));y+=img.height+20
combined.save(args.output/'E0509_UI_Guide.png',optimize=True)
print('panels',[(p.width,p.height) for p in panels], 'full',combined.size)
