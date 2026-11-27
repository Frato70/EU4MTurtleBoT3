/* Mission UI: server state is authoritative; no browser-side autonomy. */
let missionState = null, missionSeen = 0, missionPending = 0;
let missionLogSignature = null;
const missionEl = id => document.getElementById('mission-'+id);
function missionManual() {
 return !!(missionState && Date.now()-missionSeen<1500 && !missionPending && (missionState.state==='NAVIGATION' || (missionState.state==='MAPPING' && missionState.mode==='manual')) && missionState.ready && !missionState.busy && !missionState.goal_active && !missionState.external_active);
}
function missionConnect(socket) {
 missionDisconnect();
 socket.send(JSON.stringify({op:'advertise',topic:'/mission/initial_pose',type:'geometry_msgs/msg/PoseStamped'}));
 socket.send(JSON.stringify({op:'advertise',topic:'/mission/command',type:'std_msgs/msg/String'}));
 socket.send(JSON.stringify({op:'subscribe',topic:'/mission/status',type:'std_msgs/msg/String'}));
}
function missionDisconnect() { if(typeof nav2GlobalPath!=='undefined') clearMissionGraphics(); missionState=null; missionSeen=0; missionPending=0; missionRender(); }
function missionReceive(msg) {
 try {
  const old=missionState; missionState=JSON.parse(msg.data); missionSeen=Date.now();
  if(missionState.busy || missionState.goal_active || (old && old.detail!==missionState.detail)) missionPending=0;
  if(old && old.map_epoch!==missionState.map_epoch) {
   mapData=null; liveSlamMapData=null; resetTF(false);
  }
  if(missionState.busy || (!missionPathActive() && !missionPending) || (old && old.state!==missionState.state)) clearMissionGraphics();
  if(old && old.loaded_map!==missionState.loaded_map) { clearMissionGraphics(); }
  mapSourcePill.textContent=missionState.loaded_map ? 'Source: Map Server ('+missionState.loaded_map+'.yaml)' : 'Source: Live SLAM (/map)';
  missionRender();
 } catch(e) { console.error('Mission status:',e); }
}
function missionPathActive() {
 const s=missionState;
 return !!(s && Date.now()-missionSeen<1500 && !s.busy && ['MAPPING','NAVIGATION'].includes(s.state) && (s.goal_active || (s.mode==='auto' && s.external_active)));
}
function clearMissionGraphics() { nav2GlobalPath=[]; nav2PlanMessage=null; lastGoalPose=null; }
function missionRenderLog(events) {
 const log=missionEl('log');
 const signature=JSON.stringify(events);
 if(signature===missionLogSignature)return;
 missionLogSignature=signature;
 const atBottom=log.scrollHeight-log.scrollTop-log.clientHeight<32;
 log.replaceChildren(...events.map(e=>{
  const line=document.createElement('div');
  const time=document.createElement('span'); time.className='mission-log-time';
  const date=new Date(e.time); time.textContent=Number.isNaN(date.getTime())?'':date.toLocaleTimeString();
  const message=document.createElement('span'); message.textContent=e.message;
  if(e.message.startsWith('ERROR:'))line.className='mission-log-error';
  line.append(time,message); return line;
 }));
 if(atBottom)log.scrollTop=log.scrollHeight;
}
function missionRender() {
 const fresh=missionState && Date.now()-missionSeen<1500;
 const s=fresh?missionState:null; const busy=!s || s.busy || !!missionPending;
 missionEl('state').textContent=s?(s.busy?'WORKING':s.state):'OFFLINE';
 missionEl('detail').textContent=s?s.detail+(s.busy?' ('+(s.elapsed||0)+' s)':''):'Waiting for Mission Manager';
 if(s) missionRenderLog(s.events||[]);
 missionEl('start').disabled=busy || !s.ready || !['IDLE','STOPPED','MAP_LOADED','NAVIGATION'].includes(s.state);
 missionEl('stop').disabled=busy || s.state!=='MAPPING';
 missionEl('save').disabled=busy || !s.map_available || !['MAPPING','STOPPED'].includes(s.state);
 missionEl('cancel').disabled=busy || !['MAPPING','NAVIGATION'].includes(s.state) || s.mode!=='manual' || !(s.goal_active || s.external_active);
 missionEl('mode').disabled=busy || !['IDLE','STOPPED','MAPPING','MAP_LOADED','NAVIGATION'].includes(s.state);
 if(s && s.state==='MAPPING' && !missionPending) missionEl('mode').value=s.mode;
 const maps=missionEl('maps'); const names=s?.maps||[]; const prev=maps.value;
 if(JSON.stringify(Array.from(maps.options,o=>o.value))!==JSON.stringify(names)) {
   maps.replaceChildren(...names.map(n=>new Option(n+'.yaml',n))); if(names.includes(prev))maps.value=prev;
 }
 maps.disabled=busy || !['IDLE','STOPPED','MAP_LOADED'].includes(s?.state);
 missionEl('load').disabled=busy || !maps.value || !['IDLE','STOPPED','MAP_LOADED'].includes(s?.state);
 missionEl('navigate').disabled=busy || s?.state!=='MAP_LOADED' || !s.localized || !s.ready;
 missionEl('stop-nav').disabled=busy || s?.state!=='NAVIGATION';
 missionEl('localization').textContent=s?.loaded_map ? s.loaded_map+'.yaml — '+(s.localized?'AMCL pose received; check alignment':'Set Robot Pose required') : 'Select a saved map';
 const can=missionManual();
 if(typeof goalPoseBtn!=='undefined') {
   goalPoseBtn.disabled=!can;
   setPoseBtn.disabled=busy || s?.state!=='MAP_LOADED';
   if(setPoseBtn.disabled && setPoseMode) setPoseCalibrationMode(false);
   if(!missionPathActive() && !missionPending) clearMissionGraphics();
   directNavLock=!!(s && (s.goal_active || s.external_active)) || !!missionPending;
   if(!can) { if(goalPoseMode) setGoalMode(false); activeKeys.clear(); Object.values(keyMap).forEach(id=>document.getElementById(id).classList.remove('active')); }
   updateTeleopLockState();
 }
}
function missionSend(op, extra={}) {
 if(!ws || ws.readyState!==WebSocket.OPEN || !missionState || Date.now()-missionSeen>1500 || missionPending || missionState.busy) return;
 clearPressedKeys(); missionPending=Date.now();
 ws.send(JSON.stringify({op:'publish',topic:'/mission/command',msg:{data:JSON.stringify({op,...extra})}})); missionRender();
}
missionEl('start').onclick=()=>{
 if(['MAP_LOADED','NAVIGATION'].includes(missionState?.state) && !confirm('Start a new map? Current navigation will stop and localization will be unloaded. Saved maps will remain on disk.')) return;
 missionSend('start',{mode:missionEl('mode').value});
};
missionEl('stop').onclick=()=>missionSend('stop');
missionEl('cancel').onclick=()=>missionSend('cancel');
missionEl('mode').onchange=()=>{if(missionState?.state==='MAPPING')missionSend('mode',{mode:missionEl('mode').value});};
missionEl('save').onclick=()=>{const name=missionEl('name').value.trim();if(!/^[A-Za-z0-9_-]{1,64}$/.test(name)){missionEl('detail').textContent='Use letters, digits, hyphens or underscores';return;}missionSend('save',{name});};
setInterval(()=>{if(missionPending && Date.now()-missionPending>3000)missionPending=0; missionRender();},200);

missionEl('load').onclick=()=>missionSend('load',{name:missionEl('maps').value});
missionEl('navigate').onclick=()=>missionSend('navigate');
missionEl('stop-nav').onclick=()=>missionSend('stop_navigation');
missionEl('maps').onchange=missionRender;
function missionInitialPose(x,y,yaw) {
 if(!ws || ws.readyState!==WebSocket.OPEN || missionState?.state!=='MAP_LOADED' || missionState.busy) return false;
 ws.send(JSON.stringify({op:'publish',topic:'/mission/initial_pose',msg:{header:{frame_id:'map'},pose:{position:{x,y,z:0},orientation:{x:0,y:0,z:Math.sin(yaw/2),w:Math.cos(yaw/2)}}}})); return true;
}
