(() => {
  const view = $("view-vio");
  let path = [], historyMode = false, preview = false, version = 0;
  let az = -0.64, tilt = 0.62, drag = null;
  function plot(canvas, top) {
    const ctx = canvas.getContext("2d"), w = canvas.clientWidth, h = canvas.clientHeight;
    if (!w || !h) return;
    const dpr = Math.min(devicePixelRatio, 2);
    canvas.width = w * dpr; canvas.height = h * dpr; ctx.scale(dpr, dpr);
    if (!path.length) return;
    const center = [], ranges = [];
    for (let i=0;i<3;i++) {
      const values = path.map(p => p[i]), low=Math.min(...values), high=Math.max(...values);
      center.push((low+high)/2); ranges.push(high-low);
    }
    const radius = Math.max(.12, Math.hypot(...ranges.slice(0,top?2:3))/2);
    const scale = Math.min(w,h)*.38/radius;
    const project = ([x,y,z]) => {
      if (top) return [w/2+x*scale,h/2-y*scale];
      const u=x*Math.cos(az)-y*Math.sin(az), v=x*Math.sin(az)+y*Math.cos(az);
      return [w/2+scale*u,h/2-scale*(v*Math.sin(tilt)+z*Math.cos(tilt))];
    };
    const line = (a,b,color,width=1) => {
      ctx.beginPath();ctx.moveTo(...project(a));ctx.lineTo(...project(b));
      ctx.strokeStyle=color;ctx.lineWidth=width;ctx.stroke();
    };
    const floor = -ranges[2]/2, step = 10**Math.floor(Math.log10(radius));
    const grid = step * (radius/step>5 ? 2 : radius/step<2 ? .5 : 1);
    const extent = Math.ceil(radius/grid)*grid;
    for(let x=-extent;x<=extent+.001;x+=grid){
      line([x,-extent,floor],[x,extent,floor],"#d3e2e9");
      line([-extent,x,floor],[extent,x,floor],"#d3e2e9");
    }
    const pts=path.map(p=>p.map((v,i)=>v-center[i]));
    const end=pts.at(-1);
    if(!top) line(end,[end[0],end[1],floor],"#eb9747",1.5);
    ctx.lineJoin="round";ctx.lineWidth=2.3;ctx.strokeStyle="#0a888b";
    ctx.beginPath();pts.forEach(p=>ctx.lineTo(...project(p)));ctx.stroke();
    for (const [p,fill] of [[pts[0],"white"],[end,"#e78128"]]){
      ctx.beginPath();ctx.arc(...project(p),5,0,Math.PI*2);
      ctx.fillStyle=fill;ctx.fill();ctx.strokeStyle=fill==="white"?"#087f86":"white";ctx.stroke();
    }
    ctx.font="12px system-ui";ctx.fillStyle="#496779";ctx.fillText("每格 "+Number(grid.toPrecision(3))+" m",12,20);
    const origin=[0,0,0], a=project(origin);
    for (let i=0;i<(top?2:3);i++){
      const axis=[0,0,0];axis[i]=22/scale;
      const b=project(axis),x=b[0]-a[0],y=b[1]-a[1];
      ctx.beginPath();ctx.moveTo(42,h-38);ctx.lineTo(42+x,h-38+y);
      ctx.strokeStyle=ctx.fillStyle=["#a85d29","#16817e","#4769b4"][i];
      ctx.lineWidth=1.6;ctx.stroke();ctx.fillText("XYZ"[i],39+x*1.36,h-34+y*1.36);
    }
  }
  function draw(){plot($("vSpace"),false);plot($("vTop"),true);}
  const space=$("vSpace");
  space.onpointerdown=e=>{drag=[e.clientX,e.clientY,az,tilt];space.setPointerCapture(e.pointerId);};
  space.onpointermove=e=>{if(drag){az=drag[2]+(e.clientX-drag[0])*.01;tilt=Math.max(.05,Math.min(1.52,drag[3]+(e.clientY-drag[1])*.01));draw();}};
  space.onlostpointercapture=()=>drag=null;
  $("vReset").onclick=()=>{az=-.64;tilt=.62;draw();};
  new ResizeObserver(draw).observe(space);
  const labels={offline:"等待 NX 数据",waiting:"等待传感器",initializing:"正在初始化",tracking:"正在跟踪",delayed:"定位延迟过高",stale:"传感器数据中断",history:"历史轨迹",empty:"暂无历史轨迹"};
  function renderVio(s){
    path=s.path||[];
    $("vioHealth").textContent=labels[s.status]||"状态未知";
    $("vioHealth").classList.toggle("warn",["delayed","stale"].includes(s.status));
    $("vioHint").textContent=historyMode?"已保存的里程计记录 · 不代表当前位置":s.status==="offline"?"检查 NX 上的 VINS 进程和 SSH 连接":"LRCP 单目相机 · PX4 IMU · 仅供观测";
    const visual = s.timing?.visual, prediction = s.timing?.prediction;
    if (!historyMode && s.status === "tracking" && Number.isFinite(visual?.p95_ms)
        && Number.isFinite(prediction?.received_hz)) {
      $("vioHint").textContent = `视觉 P95 ${visual.p95_ms.toFixed(0)} ms · IMU 预测 ${prediction.received_hz.toFixed(1)} Hz`;
    }
    $("vSession").textContent=s.session||"未连接";
    $("vEmpty").hidden=!!path.length;
    $("vXYZ").textContent=path.length?path.at(-1).map((v,i)=>"XYZ"[i]+" "+v.toFixed(3)).join("　"):"X —　Y —　Z —";
    for (const [id,n,unit] of [["vCam",s.camera_hz," Hz"],["vImu",s.imu_hz," Hz"],["vHz",s.odom_hz," Hz"],["vDelay",s.age," ms"],["vDrop",s.drops,""],["vFeatures",s.features,""]]){
      $(id).textContent=Number.isFinite(n)?n.toFixed(unit===" Hz"?1:0)+unit:"—";
    }
    $("vDelay").classList.toggle("warn",s.status==="delayed");
    $("vCamera").hidden=!s.jpeg;$("vPlaceholder").hidden=!!s.jpeg;
    $("vPlaceholder").textContent=historyMode?"历史记录仅含轨迹":preview?"等待实时图像":"预览已关闭";
    draw();
  }
  async function poll(v){
    if(v!==version || view.hidden || document.hidden)return;
    try{
      const res=await fetch(historyMode?"/api/vio/history":"/api/vio?preview="+Number(preview),
        {headers:{"X-UAL-View":"vio"},signal:AbortSignal.timeout(4500)});
      if(!res.ok)throw Error();
      const s=await res.json();
      if(v!==version)return;
      if(s.jpeg){
        const bitmap=await createImageBitmap(new Blob([Uint8Array.from(atob(s.jpeg),c=>c.charCodeAt(0))],{type:"image/jpeg"}));
        if(v===version)$("vCamera").getContext("2d").drawImage(bitmap,0,0);
        bitmap.close();
      }
      if(v===version)renderVio(s);
    }catch{if(v===version)renderVio({status:historyMode?"empty":"offline"});}
    if(v===version&&!historyMode)setTimeout(()=>poll(v),preview?180:330);
  }
  function refresh(){
    ++version;
    if(view.hidden || document.hidden)preview=false;
    $("vioLive").setAttribute("aria-pressed",!historyMode);
    $("vioPast").setAttribute("aria-pressed",historyMode);
    $("vToggle").disabled=historyMode;
    $("vToggle").textContent=preview?"关闭预览":"开启预览";
    $("vToggle").setAttribute("aria-pressed",preview);
    renderVio({status:historyMode?"history":"waiting"});
    poll(version);
  }
  $("vToggle").onclick=()=>{preview=!preview;refresh();};
  $("vioPast").onclick=()=>{historyMode=true;preview=false;refresh();};
  $("vioLive").onclick=()=>{historyMode=false;refresh();};
  new MutationObserver(refresh).observe(view,{attributes:true,attributeFilter:["hidden"]});
  document.addEventListener("visibilitychange",refresh);
  refresh();
})();
