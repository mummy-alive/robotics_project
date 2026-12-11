'use strict';
const el = id => document.getElementById(id);
const labels = {empty:'빈 슬롯',unknown:'판독 보류',circle:'원',bar:'막대',triangle:'삼각형',square:'사각형'};
const phases = {IDLE:'대기',INIT:'시작',DEAL:'카드 배분',CHECK:'카드 검증',WAIT:'버튼 판정',DUMP:'카드 정리',END:'게임 종료',REVIEW:'확인 필요'};
const fmtCard = ([shape,n]) => (labels[shape] || '확인 중') + (n ? ' '+n : '');
let state, view='twin', online=false, sending=false, angle=-.56, zoom=1, drag=null;
const canvas=el('scene'), ctx=canvas.getContext('2d');
const token=document.querySelector('meta[name=console-key]').content;
async function act(name,body={}) {
  if(sending || !online) return;
  sending=true;
  try {
    const response=await fetch('/api/'+name,{method:'POST',headers:{'Content-Type':'application/json','X-Console-Key':token},body:JSON.stringify(body)});
    if(!response.ok) throw Error((await response.json()).error || '요청 실패');
  } catch(e){ el('notice').textContent=e.message; }
  finally{ sending=false; await refresh(); }
}
el('start').onclick=()=>act(state.active?'finish':'start');
el('reset').onclick=()=>{angle=-.56;zoom=1;draw();};
for(const button of document.querySelectorAll('[data-view]')) button.onclick=()=>{
  view=button.dataset.view;
  document.querySelectorAll('[data-view]').forEach(b=>b.classList.toggle('sel',b===button));
  el('camera').hidden=view!=='cam';canvas.hidden=view!=='twin';el('reset').hidden=view!=='twin';
  el('viewtag').textContent=view==='cam'?'●　CAMERA':'●　ISOMETRIC';
  el('gesture').textContent=view==='cam'?'Innomaker · 테이블 원본':'드래그로 회전　·　휠로 확대';
  if(view==='cam' && state?.camera_live)el('camera').src='/frame.jpg?t='+Date.now();
  draw();
};
canvas.onpointerdown=e=>{drag=e.clientX;canvas.setPointerCapture(e.pointerId);};
canvas.onpointermove=e=>{if(drag!==null){angle+=(e.clientX-drag)*.009;drag=e.clientX;draw();}};
canvas.onpointerup=canvas.onpointercancel=()=>drag=null;
canvas.addEventListener('wheel',e=>{e.preventDefault();zoom=Math.max(.65,Math.min(1.6,zoom-e.deltaY*.001));draw();},{passive:false});
function cardsText(parent,rows){
  parent.replaceChildren(...rows.map(([id,name,detail,status,kind])=>{
    const row=document.createElement('div');row.className='device';
    const icon=document.createElement('i');icon.textContent=id;
    const info=document.createElement('div'), title=document.createElement('b'),note=document.createElement('small');
    title.textContent=name;note.textContent=detail;info.append(title,note);
    const badge=document.createElement('span');badge.className='badge '+kind;badge.textContent=status;
    row.append(icon,info,badge);return row;
  }));
}
function show(s) {
  state=s; el('clock').textContent=s.time;el('link').textContent='●　로컬 연결';
  el('start').textContent=s.active?(s.stopping?'종료 대기 중':'게임 종료 요청'):(s.resume_pending?'▶　게임 계속':'▶　게임 시작');
  el('start').disabled=s.active?s.stopping:s.blocked.length>0;
  const previousStop=!s.active && s.phase==='REVIEW';
  const stoppedAt=previousStop && s.events.find(event=>event[1]===s.message)?.[0];
  const recoveredHome=previousStop && s.robot_live && s.home && /Dealer must start at HOME/.test(s.message);
  let head='시작 가능', detail='작업 구역을 확인한 뒤 게임 시작을 눌러 주세요.';
  if(s.active){
    head=phases[s.phase]||s.phase;
    detail=s.stopping?'현재 동작 뒤 종료 · 즉시 정지는 실물 비상정지 사용':s.stage||'게임 진행 중';
  } else if(s.blocked.length){
    head='시작 조건 확인'; detail=s.blocked.join('　·　');
  } else if(previousStop){
    head=recoveredHome?'새 게임 시작 가능':'이전 게임 중단';
    detail=[stoppedAt && ('이전 게임 '+stoppedAt+' 중단'),recoveredHome?'두산 HOME 확인':s.message].filter(Boolean).join(' · ');
  } else if(s.resume_pending){
    head='게임 계속 가능'; detail='직전 점수를 이어받아 A부터 배분해요.';
  } else if(s.slots.some(c=>c[0]!=='empty')){
    detail='기존 카드는 점수에서 제외하고 A부터 새 게임을 시작해요.';
  }
  const title=document.createElement('b');title.textContent=head;
  const msg=document.createElement('span');msg.textContent=detail;
  el('notice').replaceChildren(title,msg);el('notice').classList.toggle('good',s.active||(!s.blocked.length&&(!previousStop||recoveredHome)));
  el('ai').textContent=s.scores[0];el('human').textContent=s.scores[1];el('turn').textContent=s.target? s.deal+' / '+s.target:'—';
  el('phase').textContent=previousStop?'이전 게임 중단':phases[s.phase]||s.phase;
  el('registration').textContent='기준 화면　'+(s.camera_live?(s.aligned?'정렬됨':'정렬 확인'):'수신 대기');
  el('outlet').textContent='공급기 출구　'+(s.camera_live?({clear:'비어 있음',visible:'카드 끝 감지',grippable:'집기 위치',angled:'기울어짐 · 보정 대상',unknown:'판독 보류'}[s.outlet]):'수신 대기');
  s.slots.forEach((x,i)=>el('card'+'AB'[i]).textContent=s.camera_live?fmtCard(x):'프레임 대기');
  const green=s.usb.filter(p=>p.includes('5A7A055500')||p.includes('5B14033438'));
  const mcu=s.usb.some(p=>p.includes('usbserial-0001'));
  cardsText(el('devices'),[
    ['D6','두산 딜러',s.robot_live?'M0609 · ROS 2 관절 응답':s.robot,s.robot_live?(s.home?'HOME':'연결됨'):'응답 대기',s.robot_live?'on':'warn'],
    ['AI','빨간 AI 팔','SO-101 · '+s.red,s.pressing?'버튼 동작':s.red_live&&s.red_ready?'대기 자세':'확인 필요',s.red_live&&s.red_ready?'on':'warn'],
    ['◉','테이블 카메라',s.camera,s.camera_live?'수신 중':'프레임 대기',s.camera_live?'on':'warn'],
    ['↔','초록 리더 / 팔로워','USB 인식 · 추종은 별도',green.length+' / 2',green.length===2?'on':''],
    ['µ','ESP32 · 게이트 · LCD',mcu?'USB 포트 감지 · 게임에서 미사용':'no-MCU 모드 · 시리얼 미사용','미사용',''],
    ['J','4090 Judge',s.judge?'HTTP 응답 · 이번 게임은 로컬 판정':'터널 응답 없음 · 이번 게임은 로컬 판정',s.judge?'응답':'미사용',s.judge?'on':'']
  ]);
  el('axes').replaceChildren(...Array.from({length:6},(_,i)=>{const x=document.createElement('div'),k=document.createElement('small'),v=document.createElement('strong');k.textContent='J'+(i+1);v.textContent=s.robot_live?s.q[i].toFixed(1)+'°':'—';x.append(k,v);return x;}));
  el('feedrate').textContent=s.robot_live?'M0609　·　실측 6축':'M0609　·　피드백 대기';
  el('eventCount').textContent=s.events.length+'건';
  el('events').replaceChildren(...s.events.map(([time,line])=>{const li=document.createElement('li'),t=document.createElement('time');t.textContent=time;li.append(t,document.createTextNode(line));return li;}));
  if(view==='cam'){if(s.camera_live)el('camera').src='/frame.jpg?t='+Date.now();else el('camera').removeAttribute('src');}
  draw();
}
let polling=false;
async function refresh(){
  if(polling)return;polling=true;
  try {const r=await fetch('/api/state',{cache:'no-store',signal:AbortSignal.timeout(2500)});if(!r.ok)throw Error();const s=await r.json();online=true;show(s);}
  catch{online=false;el('link').textContent='연결 끊김';el('start').disabled=true;el('notice').textContent='콘솔 연결이 끊겼어요. 마지막 수신 상태를 표시하고 있어요.';}
  finally{polling=false;}
}
const matmul=(a,b)=>a.map(row=>b[0].map((_,j)=>row.reduce((v,x,k)=>v+x*b[k][j],0)));
const rotation=(axis,t)=>{const c=Math.cos(t),s=Math.sin(t);return axis===0?[[1,0,0],[0,c,-s],[0,s,c]]:axis===1?[[c,0,s],[0,1,0],[-s,0,c]]:[[c,-s,0],[s,c,0],[0,0,1]];};
function posePoints(){
 let R=rotation(0,0),p=[0,0,0],points=[p];
 state.model.forEach(({xyz,rpy},i)=>{
   p=p.map((v,j)=>v+R[j].reduce((a,b,k)=>a+b*xyz[k],0));points.push(p);
   for(const k of [2,1,0]) R=matmul(R,rotation(k,rpy[k]));
   R=matmul(R,rotation(2,state.q[i]*Math.PI/180));
 });
 points.push(p.map((v,j)=>v+.085*R[j][2]));return points;
}
function draw(){
 if(view!=='twin'||!state)return;
 const w=canvas.clientWidth,h=canvas.clientHeight;if(!w||!h)return;
 const d=window.devicePixelRatio||1;if(canvas.width!==Math.round(w*d)||canvas.height!==Math.round(h*d)){canvas.width=w*d;canvas.height=h*d;}
 ctx.setTransform(d,0,0,d,0,0);ctx.clearRect(0,0,w,h);
 const scale=Math.min(w/1.62,h/.98)*zoom,co=Math.cos(angle),si=Math.sin(angle);
 function P([x,y,z]){y-=.43;return [w*.5+scale*(x*co-y*si),h*.63+scale*((x*si+y*co)*.45-z*.86)];}
 function line(a,b,c,width=1){const u=P(a),v=P(b);ctx.beginPath();ctx.moveTo(...u);ctx.lineTo(...v);ctx.strokeStyle=c;ctx.lineWidth=width;ctx.lineCap='round';ctx.stroke();}
 function poly(ps,fill,stroke){ctx.beginPath();ps.forEach((pt,i)=>{const p=P(pt);i?ctx.lineTo(...p):ctx.moveTo(...p);});ctx.closePath();ctx.fillStyle=fill;ctx.fill();if(stroke){ctx.strokeStyle=stroke;ctx.lineWidth=1;ctx.stroke();}}
 function box(x,y,z,a,b,t,top,side){let xl=x-a/2,xr=x+a/2,yn=y-b/2,yf=y+b/2;const corners=[[xl,yn],[xr,yn],[xr,yf],[xl,yf]];for(let i=0;i<4;i++){let a=corners[i],b=corners[(i+1)%4];poly([[...a,z],[...b,z],[...b,z+t],[...a,z+t]],side);}poly(corners.map(v=>[...v,z+t]),top,'#75907d');}
 const glow=ctx.createRadialGradient(w*.48,h*.5,4,w*.5,h*.5,w*.62);glow.addColorStop(0,'#31483b');glow.addColorStop(1,'#12201c');ctx.fillStyle=glow;ctx.fillRect(0,0,w,h);
 for(let i=-2;i<2;i+=.10){line([i,-1.5,-.07],[i,2,-.07],'#304039',.6);line([-2,i,-.07],[2,i,-.07],'#304039',.6);}
 box(.02,.45,-.05,.99,1.17,.05,'#435c4b','#273c32');
 for(let i=-.4;i<.52;i+=.1)line([i,-.1,.001],[i,1.02,.001],'#516957',.55);
 for(let i=0;i<1.01;i+=.1)line([-.46,i,.001],[.51,i,.001],'#516957',.55);
 function tag(pt,str,color){let [x,y]=P(pt);ctx.font='600 10px ui-monospace, monospace';let tw=ctx.measureText(str).width;ctx.fillStyle='#15251ff0';ctx.fillRect(x-tw/2-5,y-10,tw+10,15);ctx.fillStyle=color;ctx.textAlign='center';ctx.fillText(str,x,y+1);}
 box(-.06,.47,.005,.16,.15,.092,'#71889a','#3a5266');box(-.06,.47,.098,.10,.13,.024,'#e0e3d4','#92a391');tag([-.13,.43,.15],'FEED','#ddedd8');
 function slot(x,side,i){const y=.735; const [shape,n]=state.camera_live?state.slots[i]:['unknown',0];box(x,y,.018,.153,.192,.044,'#73867b','#485c51');
  if(shape!=='empty'){box(x,y,.063,.130,.165,.007,'#e4e7d8','#b3baa9');const pip=[[0,0],[-.032,-.041],[.032,.041],[.032,-.041],[-.032,.041]];
  for(let j=0;j<n;j++){const u=x+pip[j][0],v=y+pip[j][1],z=.072;let pts,color;
   if(shape==='triangle'){pts=[[-.014,.009],[.014,.009],[0,-.018]];color='#d0785a';}
   else if(shape==='circle'){pts=Array.from({length:16},(_,k)=>[.013*Math.cos(k*.393),.013*Math.sin(k*.393)]);color='#547ca6';}
   else{let a=shape==='bar'?.024:.013,b=shape==='bar'?.005:.013;pts=[[-a,-b],[a,-b],[a,b],[-a,b]];color=shape==='bar'?'#488476':'#c9aa57';}
   poly(pts.map(([a,b])=>[u+a,v+b,z]),color);
  }}tag([x,y+.145,.035],side+'  '+(shape==='unknown'?'?':n),'#f0f6e5');}
 slot(-.125,'A',0);slot(.085,'B',1);
 box(.33,.72,.006,.15,.15,.025,'#334238','#222c25');
 const ring=Array.from({length:40},(_,i)=>[.33+.056*Math.cos(i*Math.PI/20),.72+.056*Math.sin(i*Math.PI/20),state.pressing?.035:.052]);poly(ring,state.pressing?'#f4d165':'#db6655','#f18570');tag([.34,.84,.032],'AI','#f7c2a8');
 box(0,0,0,.15,.15,.036,'#798d7e','#39473e');
 if(state.robot_live){let points=posePoints();for(let j=0;j<points.length-1;j++){let a=points[j],b=points[j+1],width=Math.max(3,scale*(j>=6?.022:.049));line(a,b,'#151e19',width+3);line(a,b,j===6?'#819089':'#abb7a7',width);line(a,b,j===6?'#bcc3b9':'#dbe2d4',width*.52);let q=P(b);ctx.beginPath();ctx.arc(...q,width*.44,0,Math.PI*2);ctx.fillStyle=j===6?'#719267':'#647b69';ctx.fill();}tag([0,0,.18],'M0609','#d7eea4');}
}
new ResizeObserver(draw).observe(canvas);refresh();setInterval(refresh,600);
