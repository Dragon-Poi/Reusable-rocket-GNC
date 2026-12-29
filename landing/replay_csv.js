// 由浏览器读取用户选择的本地 CSV。列名和曲线顺序由 replay.py 与内嵌报告共用。
function parseFlightCSV(text, schema, labels) {
  // 允许带引号的逗号、换行和双引号（例如中断原因），以及 Windows 的 BOM、CRLF。
  const samples=[], times=[], errors=[];
  let header, origin, cells=[], field="", quoted=false;
  function finishRow() {
    cells.push(field);
    const values=cells;
    cells=[]; field="";
    if(values.length===1 && !values[0].trim())return;
    if(!header) {
      header=values;
      if(!["event","ut_s","height_m"].every(k=>header.includes(k)))
        throw Error("飞行 CSV 缺少 event、ut_s 或 height_m 列");
      return;
    }
    const row=Object.create(null);
    header.forEach((key,i)=>row[key]=values[i]??"");
    if(row.event==="error" && row.error)errors.push(row.error);
    const ut=number(row.ut_s);
    if(row.event!=="control" || row.valid==="False" || ut===null)return;
    origin??=ut;
    if(ut-origin<times.at(-1))throw Error("采样时间倒退，请检查是否合并了多次飞行");
    samples.push(row);
    times.push(ut-origin);
  }
  function number(s) {
    return s?.trim() && Number.isFinite(+s) ? +s : null;
  }
  for(let i=text.charCodeAt(0)===0xfeff?1:0;i<text.length;i++) {
    const c=text[i];
    if(c==='"') {
      if(quoted && text[i+1]==='"'){field+='"'; i++}
      else quoted=!quoted;
    } else if(!quoted && c===","){cells.push(field);field=""}
    else if(!quoted && (c==="\n" || c==="\r")) {
      finishRow();
      if(c==="\r" && text[i+1]==="\n")i++;
    } else field+=c;
  }
  if(quoted)throw Error("CSV 引号不完整");
  if(field || cells.length)finishRow();
  if(!samples.length)throw Error("日志中没有有效的控制采样");

  const data={labels, interrupted:!!errors.length, time:times.map(t=>+t.toFixed(6)),
    phase:[],reason:[],legs:[],alt:[],horizontalTarget:[],correctionForce:[],viewRadius:[]};
  for(const [key,column] of Object.entries(schema.columns))
    data[key]=samples.map(r=>number(r[column]));
  const positions=[], info=[], transitions=[];
  const series=schema.series.map(([key,scale])=>samples.map(r=>{
    const v=number(r[key]);return v===null?null:v/scale;
  }));
  let deployed=null, initialRadius;
  for(const [i,row] of samples.entries()) {
    let phase=row.phase||"unknown";
    if(phase==="landing_burn") {
      if(row.plan_status==="align_above_target")phase="alignment";
      else if(["alignment","final_descent"].includes(data.phase.at(-1)) ||
              /^landing_alignment_(complete|reserve|timeout)$/.test(row.phase_reason))phase="final_descent";
    }
    if(row.phase_changed==="True" || (i && phase!==data.phase.at(-1)))transitions.push(times[i]);
    data.phase.push(phase);data.reason.push(row.phase_reason||"");
    if(["True","False"].includes(row.legs_command))deployed=row.legs_command==="True";
    data.legs.push(deployed);
    data.up[i]??=number(row.vertical_speed_mps);
    const xyz=schema.position.map(k=>number(row[k]));
    const radius=xyz.includes(null)?null:Math.hypot(...xyz);
    positions.push(radius?xyz:null);
    if(!i)initialRadius=radius;
    data.alt.push(radius && initialRadius?+(radius-initialRadius).toFixed(4):null);
    const e=data.east[i],n=data.north[i],h=data.leg[i];
    const distance=e===null || n===null?null:Math.hypot(e,n);
    data.horizontalTarget.push(row.phase==="landing_burn" && distance!==null && h!==null?
      Math.min(.25*distance,22,Math.max(1,.15*h)):null);
    const force=["east","north","vertical"].map(axis=>number(row["control_"+axis+"_thrust_n"]));
    data.correctionForce.push(phase==="correction_burn" && !force.includes(null)?Math.hypot(...force):null);
    data.viewRadius.push(Math.max(1.25,1.12*distance));
    const margin=data.margin[i]!==null?data.margin[i].toFixed(2)+" m":
      ({"-inf":"−∞ m","inf":"+∞ m"}[row.plan_braking_margin_m]||"无数据");
    const escape=s=>String(s||"").replaceAll("&","&amp;").replaceAll("<","&lt;").replaceAll(">","&gt;");
    info.push([times[i],Object.hasOwn(labels,phase)?labels[phase]:"未知阶段",
      escape(row.phase_reason),escape(row.plan_status),margin]);
  }
  // 俯视镜头使用和 Python 预生成时一致的逆向包络与两级平滑。
  const radii=data.viewRadius;
  for(let i=radii.length-2;i>=0;i--)radii[i]=Math.max(radii[i],radii[i+1]);
  for(let k=0;k<2;k++)for(let i=1;i<times.length;i++)
    radii[i]+=(radii[i-1]-radii[i])*Math.exp(-(times[i]-times[i-1])/.75);
  data.viewRadius=radii.map(r=>+r.toFixed(6));

  const start=positions.find(Boolean);
  let xyz;
  if(start) {
    const [x,y,z]=start,lon=Math.atan2(z,x),lat=Math.atan2(y,Math.hypot(x,z));
    const a=Math.sin(lon),b=Math.cos(lon),c=Math.sin(lat),d=Math.cos(lat);
    xyz=[[-a,0,b],[-c*b,d,-c*a],[d*b,c,d*a]].map(axis=>
      positions.map(p=>p && axis.reduce((sum,v,j)=>sum+v*(p[j]-start[j]),0)));
  } else xyz=[times.map(()=>0),times.map(()=>0),data.height];
  return {data,errors,xyz,info,transitions,series,hasPosition:!!start};
}

(() => {
  "use strict";
  const $=id=>document.getElementById(id);
  const schema=JSON.parse($("csv-schema").textContent);
  const input=$("csv-files"), takes=$("takes"), status=$("csv-status");
  const track=$("trajectory"), chart=$("telemetry"), note=$("trajectory-note");
  const embedded=JSON.parse($("flight").textContent);
  const original={
    data:embedded, errors:Array.from($("errors").children,p=>p.textContent),
    xyz:["x","y","z"].map(k=>track.data[0][k]), info:track.data[0].customdata,
    transitions:chart.layout.shapes.slice(1).map(s=>s.x0),
    series:chart.data.map(s=>s.y),hasPosition:note.textContent.startsWith("KSP")
  };
  const names=[takes.options[0].text.replace(/ · 内嵌$/,"")],files=[null];
  let active=0;
  $("format").value=window.innerWidth<570?"strip":"wide";
  let unmount=mountReplay(embedded);

  async function updatePlots(log) {
    const {xyz:[x,y,z],info,transitions,series,hasPosition}=log;
    const first=Math.max(0,z.findIndex(Number.isFinite));
    const mode=info.length===1?"lines+markers":"lines";
    const path={...track.data[0],x,y,z,mode,customdata:info};
    const marker={...track.data[1],x:[x[first]],y:[y[first]],z:[z[first]]};
    const scene=structuredClone(track.layout.scene);
    scene.zaxis.title.text=hasPosition?"相对起点向上 (m)":"离地高度 (m)";
    for(const axis of ["xaxis","yaxis","zaxis"])scene[axis].autorange=true;
    const traces=chart.data.map((trace,i)=>({...trace,x:log.data.time,y:series[i],mode}));
    const shapes=[{...chart.layout.shapes[0],x0:0,x1:0},...transitions.map(t=>({
      type:"line",xref:"x3",yref:"paper",x0:t,x1:t,y0:0,y1:1,layer:"below",
      line:{color:"#82918e",width:1,dash:"dot"}
    }))];
    const annotations=log.data.margin.some(Number.isFinite)?[]:[{x:.5,y:.5,xref:"x3 domain",
      yref:"y3 domain",text:"没有有限的制动余量",showarrow:false}];
    const layout={...chart.layout,shapes,annotations};
    for(const key of ["xaxis","xaxis2","xaxis3","yaxis","yaxis2","yaxis3"])
      layout[key]={...layout[key],autorange:true};
    await Promise.all([
      Plotly.react(track,[path,marker],{...track.layout,scene}),
      Plotly.react(chart,traces,layout)
    ]);
    note.textContent=hasPosition?"KSP 质心轨迹，以首个有效位置采样为原点。各轴独立缩放。":
      "这份日志只有离地高度，轨迹沿竖轴绘制，东西和南北坐标置零。";
  }
  async function load(index) {
    const engineering=document.body.classList.contains("analysis");
    takes.disabled=$("open-csv").disabled=true;
    status.textContent="正在载入 "+names[index]+"…";
    try {
      // 校验通过后才替换当前画面，文件损坏时可以继续播放原记录。
      const log=index?parseFlightCSV(await files[index].text(),schema,embedded.labels):original;
      unmount();
      $("studio").inert=$("analysis").inert=document.querySelector(".deck").inert=true;
      try {
        await updatePlots(log);
      } catch(error) {
        await updatePlots(original);
        active=0;
        unmount=mountReplay({...embedded,analysis:engineering});
        throw error;
      }
      active=index;
      $("errors").replaceChildren(...log.errors.map(message=>{
        const p=document.createElement("p");p.className="error";p.textContent=message;return p;
      }));
      unmount=mountReplay({...log.data,target:embedded.target,radius:embedded.radius,analysis:engineering});
      status.textContent="";
    } catch(e) {
      status.textContent=names[index]+" 载入失败 · "+e.message;
    } finally {
      $("studio").inert=$("analysis").inert=document.querySelector(".deck").inert=false;
      document.title="飞行回放 · "+names[active];
      takes.value=String(active);
      takes.disabled=$("open-csv").disabled=false;
    }
  }
  $("open-csv").onclick=()=>input.click();
  input.onchange=()=>{
    const chosen=Array.from(input.files);
    input.value="";
    let first;
    for(const file of chosen) {
      let i=files.findIndex(f=>f && f.name===file.name && f.size===file.size && f.lastModified===file.lastModified);
      if(i<0) {
        i=files.length;files.push(file);names.push(file.name);
        takes.add(new Option(file.name,String(i)));
      } else files[i]=file;
      first??=i;
    }
    if(first!==undefined)load(first);
  };
  takes.onchange=()=>{load(+takes.value);takes.blur()};
})();
