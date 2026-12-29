// 以首帧游戏时间为零点。离散指令保持到下一次采样，只有连续遥测参与插值。
function mountReplay(data) {
  "use strict";
  const $ = id => document.getElementById(id);
  const events = new AbortController();
  const {signal} = events;
  $("sample-info").textContent="";
  $("jump").replaceChildren();
  $("markers").replaceChildren();
  $("modules").setAttribute("aria-pressed","false");
  $("calculation").hidden=true;
  const times = data.time, last = times.length - 1, duration = times[last];
  const clamp = (x, a, b) => Math.min(b, Math.max(a, x));
  const mix = (a, b, f) => a + (b - a) * f;
  const finite = Number.isFinite;
  const norm = (x, y) => finite(x) && finite(y) ? Math.hypot(x, y) : null;
  const magnitude = n => finite(n) ? Math.abs(n) : null;
  const percent = n => finite(n) ? 100 * n : null;
  const formats = [0,1,2,3].map(d => new Intl.NumberFormat("en-US", {
    minimumFractionDigits:d, maximumFractionDigits:d
  }));
  const fmt = (n, d=0) => finite(n) ? formats[d].format(n) : "—";
  const metres = (n, d=0) => fmt(n,d) + " m";
  const velocity = n => fmt(n,2) + " m/s";
  function clock(t) {
    const cs = Math.round(t * 100);
    return String(Math.floor(cs / 6000)).padStart(2,"0") + ":" +
      String(Math.floor(cs / 100) % 60).padStart(2,"0") + "." + String(cs % 100).padStart(2,"0");
  }
  function put(node, value) {
    if (node.textContent !== value) node.textContent = value;
  }
  function indexAt(t) {
    let a = 0, b = times.length;
    while (a + 1 < b) {
      const m = (a+b) >> 1;
      if (times[m] <= t) a = m; else b = m;
    }
    return a;
  }

  // 时间轴同时索引主阶段、低空对点及收放腿事件。缺省数据不补造事件。
  const chapters = [];
  const names = {...data.labels, correction_align:"转向对准",
    terminal_coast:"无动力滑行", correction_burn:"高空修正", touchdown_shutdown:"接地关机"};
  for (let i=0; i<=last; i++) {
    const phase = data.phase[i];
    if (i===0 || phase !== data.phase[i-1]) {
      chapters.push({i, phase, label:names[phase] || "飞行遥测"});
    }
    if (i && data.legs[i] !== data.legs[i-1] && data.legs[i] !== null) {
      chapters.push({i, phase, label:data.legs[i] ? "展开着陆腿" : "收起着陆腿"});
    }
  }
  for (const {i,label} of chapters) {
    $("jump").add(new Option(clock(times[i]) + "　" + label,i));
    if (duration) {
      const marker = document.createElement("i");
      marker.style.left = (times[i]/duration*100) + "%";
      $("markers").append(marker);
    }
  }
  const firstOf = p => data.phase.indexOf(p);
  const isLanding = phase => ["landing_burn","alignment","final_descent"].includes(phase);
  const launch = firstOf("launch_ascent"), coast = firstOf("terminal_coast");
  const correction = firstOf("correction_burn"), burn = firstOf("landing_burn");
  const approach = firstOf("final_descent"), touchdown = firstOf("touchdown_shutdown");
  const goal = launch < 0 ? null : data.goal[launch];
  const highest = data.alt.some(finite) ? data.alt : data.height;
  const peak = highest.reduce((best,n,k) => finite(n) && (!finite(highest[best]) || n>highest[best]) ? k : best,0);
  const startRange = norm(data.east[0],data.north[0]);
  const initialMiss = norm(data.predEast[correction],data.predNorth[correction]);
  const trail = $("map"), ctx = trail.getContext("2d");
  let time=0, index=0, playing=false, analysis=false, lastPlot=-1, lastPaint=0;
  let previousWall=0, frame=0, rate=+$("rate").value;
  const hero = $("value"), details = document.querySelector(".readings dl");
  const cells = details.querySelectorAll("div");
  function sample(t,i) {
    const j = Math.min(i+1,last);
    const f = times[j] > times[i] ? clamp((t-times[i])/(times[j]-times[i]),0,1) : 0;
    const s = {};
    for (const key of ["alt","height","up","leg","east","north","ve","vn","du","viewRadius",
                        "predEast","predNorth","angle","rate","fuel","stop","impact","margin","thrust"]) {
      const a = data[key][i], b = data[key][j];
      s[key] = finite(a) && finite(b) ? mix(a,b,f) : a;
    }
    for (const key of ["phase","apex","goal","count","targetSpeed","horizontalTarget","throttle","maxThrust","legs",
                        "mass","gravity","verticalError","correctionForce"]) {
      s[key] = data[key][i];
    }
    s.miss = norm(s.predEast,s.predNorth);
    s.range = norm(s.east,s.north);
    s.horizontal = norm(s.ve,s.vn);
    s.tilt = finite(s.du) ? Math.acos(clamp(s.du,-1,1))*180/Math.PI : null;
    s.cutoff = s.phase==="terminal_coast" && coast>=0 && t-times[coast]<2;
    s.calc = calculations.get(s.cutoff ? data.reason[coast] : s.phase) ?? calculations.get(s.phase);
    return s;
  }

  // 公式用于解释飞控的运算。连续读数与画面共用插值，控制指令保持到下一次采样。
  // 只有本地固定的数学排版使用 HTML，日志值一律按纯文本填入。
  const calculations = new Map([
    ["prelaunch", {
      source:"state_machine", title:"起飞推重比", formula:"T<sub>最大</sub> / (m g) &gt; 1",
      result:s=>fmt(s.mass*s.gravity>0 && finite(s.maxThrust)?s.maxThrust/(s.mass*s.gravity):null,2)
    }],
    ["countdown", {
      source:"state_machine", title:"剩余时间", formula:"t<sub>剩</sub> = max(0, t<sub>倒计时</sub> − Δt)",
      result:s=>fmt(s.count,1)+" s"
    }],
    ["launch_ascent", {
      source:"guidance", title:"无动力外推最高点", formula:"h<sub>顶</sub> = max ‖r(t)‖ − R<sub>起飞</sub>",
      result:s=>metres(s.apex)
    }],
    ["predicted_apex_target", {
      source:"state_machine", title:"关机判据", formula:"h<sub>预测顶点</sub> ≥ h<sub>目标</sub>",
      result:()=>metres(goal)
    }],
    ["landing_fuel_reserve", {
      source:"state_machine", title:"保留着陆燃料", formula:"m<sub>剩余燃料</sub> ≤ m<sub>预算</sub>",
      result:()=>fmt(data.fuelBudget[coast])+" kg"
    }],
    ["terminal_coast", {
      source:"state_machine", title:"预测落点偏差", formula:"d<sub>预</sub> = √(E<sub>预</sub>² + N<sub>预</sub>²)",
      result:s=>metres(s.miss,1)
    }],
    ["correction_align", {
      source:"state_machine", title:"修正点火条件", formula:"α ≤ 8°　且　ω ≤ 0.12 rad/s",
      result:s=>!finite(s.angle)||!finite(s.rate)?"—":s.angle<=8 && s.rate<=.12?"已对准":"对准中"
    }],
    ["correction_burn", {
      source:"controller", title:"沿修正方向的推力需求", formula:"F = m d<sub>∥</sub> / [1.2 max(8, t<sub>剩</sub>)]",
      result:s=>fmt(finite(s.correctionForce)?s.correctionForce/1000:null,2)+" kN"
    }],
    ["ballistic_descent", {
      source:"guidance", title:"制动余量", formula:"Δh = h<sub>腿端</sub> − d<sub>制动</sub>",
      result:s=>metres(s.margin)
    }],
    ["landing_burn", {
      source:"guidance", title:"按剩余高度规划竖速", formula:"v<sub>目标</sub> = −√(v<sub>触地</sub>² + 2a h<sub>余</sub>)",
      result:s=>velocity(s.targetSpeed)
    }],
    ["alignment", {
      source:"controller", title:"位置外环 · 目标横速", formula:"v<sub>横</sub> = min(0.25 d, v<sub>上限</sub>)",
      result:s=>velocity(s.horizontalTarget)
    }],
    ["final_descent", {
      source:"controller", title:"竖直速度误差", formula:"e = v<sub>目标</sub> − v<sub>实测</sub>",
      // 两帧之间实测竖速在变，目标竖速仍为上一条指令。缺测时回退到控制器记录值。
      result:s=>velocity(finite(s.targetSpeed) && finite(s.up)?s.targetSpeed-s.up:s.verticalError)
    }],
    ["touchdown_shutdown", {
      source:"runtime", title:"东西与南北偏差合成", formula:"d = √(E² + N²)",
      result:s=>metres(s.range,3)
    }]
  ]);
  let shownCalculation;
  function calculation(s) {
    const calc=s.calc;
    if(calc!==shownCalculation) {
      shownCalculation=calc;
      $("calculation").hidden=!calc;
      if(calc) {
        put($("source"),calc.source+".py");
        put($("calculation-name"),calc.title);
        $("formula").innerHTML=calc.formula;
      }
    }
    if(calc)put($("result"),calc.result(s));
  }

  // 同一段内固定速度尺，防止目标线和实际值在自动缩放时一起移动。
  const speedScales = [];
  for (let i=0; i<=last; i++) {
    const landing = isLanding(data.phase[i]);
    if (!landing && data.phase[i]!=="correction_burn") continue;
    const scale = data.phase[i]===data.phase[i-1] ? speedScales[i-1] : {horizontal:1,vertical:1,distance:1};
    scale.horizontal = Math.max(scale.horizontal,norm(data.ve[i],data.vn[i]),data.horizontalTarget[i]);
    scale.vertical = Math.max(scale.vertical,Math.abs(data.up[i]),landing?Math.abs(data.targetSpeed[i]):0);
    scale.distance = Math.max(scale.distance,norm(data.east[i],data.north[i]));
    speedScales[i] = scale;
  }
  function speedBar(id,actual,target,observation) {
    const row=$(id), track=row.querySelector(".meter"), marker=track.querySelector("i");
    const goalLabel=row.querySelector(".goal");
    const maximum=speedScales[index][id]*1.05;
    // 条长对应速率，文字保留竖直分量的正负号。高空直接控推力，无速度指令。
    const fraction = v => (100*clamp(Math.abs(v)/maximum,0,1))+"%";
    put(row.querySelector("b"),velocity(actual));
    put(goalLabel,finite(target)?"目标 "+velocity(target):observation);
    goalLabel.classList.toggle("observed",!finite(target));
    track.firstElementChild.style.width=finite(actual)?fraction(actual):"0";
    marker.hidden=!finite(target);
    if(!marker.hidden)marker.style.left=fraction(target);
  }

  // 细竖线标出目标或触发阈值。决策来自已经记录的状态与指令。
  function instruments(s) {
    const percentText = fmt(percent(s.throttle),1) + "%";
    const speed = ["竖直速度",velocity(s.up)], power = ["油门指令",percentText];
    const distance = ["当前水平距离",metres(s.range,2)];
    const tilt = ["实测倾角",fmt(s.tilt,1)+"°"];
    const fuel = ["主推进剂",fmt(s.fuel)+" kg"];
    const predicted = ["无动力预测偏差",metres(s.miss,1)];
    calculation(s);
    put($("phase"),names[s.phase] || "飞行遥测");
    const correctionBurn=s.phase==="correction_burn";
    const tracking=!!speedScales[index];
    details.hidden=tracking;
    $("speeds").hidden=!tracking;
    if(tracking) {
      speedBar("horizontal",s.horizontal,correctionBurn?null:s.horizontalTarget,correctionBurn?"实测":"");
      speedBar("vertical",s.up,correctionBurn?null:s.targetSpeed,
        !finite(s.up)?"":s.up>0?"上升":s.up<0?"下降":"竖直静止");
    }
    function show(q,label,n,unit,d,limit,ref,rows,action,reference="") {
      put($("question"),q); put($("caption"),label);
      put($("reference"),finite(ref)?reference:"");
      put(hero,fmt(n,d)); put($("unit"),finite(n)?unit:"");
      const max = Math.max(1,limit||0,ref||0,n||0);
      $("bar").style.width = (finite(n)?clamp(n/max,0,1)*100:0)+"%";
      $("tick").hidden = !finite(ref);
      if (finite(ref)) $("tick").style.left = clamp(ref/max*100,0,100)+"%";
      rows?.forEach(([key,v],i) => {
        put(cells[i].firstElementChild,key); put(cells[i].lastElementChild,v);
      });
      put($("action"),data.interrupted && index===last ? "日志中断，查看工程分析" : action);
    }
    switch(s.phase) {
      case "prelaunch":
        show("目标离发射台有多远？","当前水平距离",s.range,"m",2,startRange,data.radius,
          [["目标高度",metres(goal)],tilt,fuel],"检查姿态与可用推力");
        break;
      case "countdown":
        show("起飞条件满足了吗？","起飞倒计时",s.count,"s",1,3,null,
          [distance,tilt,fuel],"保持竖直，等待点火");
        break;
      case "launch_ascent":
        show("现在关机，能飞多高？","预计最高点",s.apex,"m",0,goal*1.05,goal,
          [["目标高度",metres(goal)],speed,fuel],s.throttle===1?"全油门上升":"检查上升推力");
        break;
      case "terminal_coast":
        if (s.cutoff) {
          show("为什么现在关机？","关机时预测最高点",data.apex[coast],"m",0,goal*1.05,goal,
            [["目标高度",metres(goal)],[data.alt[coast]===null?"关机时离地":"关机时相对高度",metres(highest[coast])],speed],
            data.reason[coast]==="landing_fuel_reserve"?"保留着陆燃料，停止上升推力":
            data.reason[coast]==="predicted_apex_target"?"预测达标，关闭油门":"关闭油门，惯性上升");
        } else {
          show("继续滑行，会偏多远？","无动力预测偏差",s.miss,"m",1,startRange,data.radius,
            [["预计最高点",metres(s.apex)],distance,["目标圈半径",metres(data.radius,1)]],
            "滑行中，持续更新预测落点");
        }
        break;
      case "correction_align":
        show("火箭转到位了吗？","指向误差",s.angle,"°",1,80,8,
          [predicted,["点火指向要求","≤ 8°"],["角速度",fmt(s.rate,2)+" rad/s"]],"RCS 转向，对准修正方向");
        break;
      case "correction_burn":
        show("预测落点靠近了吗？","无动力预测偏差",s.miss,"m",1,initialMiss*1.05,data.radius,
          null,s.throttle>0?"按预测偏差修正推力":"等待姿态满足点火要求","目标圈 ≤ "+metres(data.radius,1));
        break;
      case "ballistic_descent": {
        const threshold = finite(s.stop)?Math.max(35,.1*s.stop):null;
        show("还剩多少制动余量？","高度减去制动距离",s.margin,"m",0,s.leg,threshold,
          [["预计制动距离",metres(s.stop)],["余量触发线",metres(threshold)],predicted],"回正箭体，监测着陆点火条件");
        break;
      }
      case "alignment": {
        const tolerance=Math.min(4,data.radius/2);
        show("位置和横速都达标了吗？","当前水平距离",s.range,"m",2,speedScales[index].distance*1.05,
          tolerance,null,"目标高度 "+metres(s.goal)+"　对点横速 ≤ 1.5 m/s","对点 ≤ "+metres(tolerance,2));
        break;
      }
      case "final_descent":
      case "landing_burn":
        if (s.phase==="final_descent" || (finite(s.leg) && s.leg<=80)) {
          show("还偏多远，下降多快？","当前水平距离",s.range,"m",2,speedScales[index].distance*1.05,0,
            null,s.legs?"展开着陆腿，准备接地":s.throttle===0?"收油，调整下降速度":"调节油门，继续下降",
            "目标 0 m");
        } else {
          show("还要多远才能刹住？","预计制动距离",s.stop,"m",0,s.leg*1.05,s.leg,null,
            s.throttle===1?"全油门制动，优先减速":"分配推力，制动并修正横移","可用高度 "+metres(s.leg));
        }
        break;
      case "touchdown_shutdown": {
        const prev = Math.max(0,index-1);
        const vz = data.contactSpeed[index] ?? magnitude(data.up[prev]);
        show("落点离目标有多远？","水平落点误差",s.range,"m",3,
          s.range<1?1:data.radius,s.range<1?null:data.radius,
          [["触地竖直估速",velocity(vz)],["触地水平估速",velocity(norm(data.ve[prev],data.vn[prev]))],
           ["目标圈半径",metres(data.radius,1)]],
          s.range===null?"触地关机":s.range<=data.radius?"触地关机，落在目标圈内":"触地关机，落在目标圈外");
        break;
      }
      default:
        show("飞行遥测","记录高度",s.height,"m",1,highest[peak],null,[speed,power,fuel],"按日志回放");
    }
    const display = (id,label,v) => {
      const box = $(id);
      if (!box.firstChild) box.append(document.createTextNode(""),document.createElement("b"));
      if (box.firstChild.data!==label) box.firstChild.data=label;
      put(box.lastChild,v);
    };
    display("height",s.alt===null?"当地离地":"相对起点",metres(s.alt??s.height));
    if(correctionBurn)display("speed","实测倾角",tilt[1]);
    else if(tracking)display("speed","目标平面高度差",metres(s.leg,1));
    else display("speed","竖直速度",velocity(s.up));
    display("power","油门",percentText);
    put($("elapsed"),"T+ "+clock(time));
  }
  const alignStart = firstOf("alignment");
  // 剖面是时间驱动的阶段示意，俯视图才按目标坐标等比例绘制。
  const aqua="#89cddd", cream="#f5f5f5", orange="#f49a3d", dim="#a5adb7";
  function line(points,color,width=1,dash=[]) {
    ctx.beginPath();
    points.forEach(([x,y],i) => i?ctx.lineTo(x,y):ctx.moveTo(x,y));
    ctx.strokeStyle=color; ctx.lineWidth=width; ctx.setLineDash(dash); ctx.stroke(); ctx.setLineDash([]);
  }
  function dot(x,y,r,color,fill=false) {
    ctx.beginPath(); ctx.arc(x,y,r,0,Math.PI*2);
    if(fill){ ctx.fillStyle=color; ctx.fill(); }
    else { ctx.lineWidth=1.5;ctx.strokeStyle=color;ctx.stroke(); }
  }
  function text(str,x,y,size=17,color=dim,align="center",bold=false) {
    ctx.font=(bold?"600 ":"")+size+"px 'Segoe UI','Microsoft YaHei',sans-serif";
    ctx.textAlign=align;ctx.textBaseline="middle";ctx.fillStyle=color;ctx.fillText(str,x,y);
  }
  function shape(path,color) {ctx.fillStyle=color;ctx.fill(new Path2D(path))}
  // 箭体始终平行于轨迹切线。滑行时绕屏幕内的横轴转向，下降段箭尾先行。
  const descent = firstOf("ballistic_descent");
  const turnStart = Math.max(times[peak], times[descent] ?? 0);
  function rocket(x,y,angle,s) {
    ctx.save();ctx.translate(x,y);ctx.rotate(angle);
    const turn = launch<0 ? 1 : clamp((time-turnStart)/.9,0,1);
    const projection=Math.cos(turn*Math.PI);
    const power=finite(s.thrust)&&s.maxThrust>0?s.thrust/s.maxThrust:s.throttle;
    const metal=ctx.createLinearGradient(-8,0,8,0);
    for(const [p,c] of [[0,"#292a2e"],[.09,"#545559"],[.28,"#a4a4a6"],[.58,"#efefed"],[.8,"#c6c6c4"],[1,"#48494b"]])
      metal.addColorStop(p,c);
    function body() {
      ctx.save();ctx.scale(1,projection);
      const rect=(x,y,w,h,c)=>{ctx.fillStyle=c;ctx.fillRect(x,y,w,h)};
      if (power>0 && s.phase!=="touchdown_shutdown") {
        const length=(8+24*Math.sqrt(power))*(1+.06*Math.sin(time*47));
        const flame=ctx.createLinearGradient(0,35,0,35+length);
        flame.addColorStop(0,"#fff8cd");flame.addColorStop(.38,"#ffaf45");flame.addColorStop(1,"#ff803000");
        shape("M-4 35Q-6 42 0 "+(35+length)+"Q6 42 4 35Z",flame);
      }
      // 箭体分段、管线、折叠支架和发动机喷管。
      shape("M-7 29V-24Q-7-36 0-40Q7-36 7-24V29Z",metal);
      rect(-7,-23,14,1.3,"#3e4144");
      rect(-7,-21,14,1,"#fff9");
      rect(-7,1,14,26,"#0e1114aa");
      for(const row of [-16,-4,0,15,23,27]){
        rect(-7,row,14,.8,"#111419aa");rect(-7,row+1,14,.6,"#fff6");
      }
      rect(-4,-21,.8,46,"#23242988");
      rect(-3,-21,.65,46,"#f1f1f19c");
      for(const sign of [-1,1]){
        ctx.save();ctx.scale(sign,1);
        shape("M6-23L12-22L12-16L7-14Z","#626367");
        for(let i=8;i<12;i+=1.4)rect(i,-21,.55,5,"#222329");
        if(s.legs || (s.legs===null && launch>=0 && index<launch)) {
          line([[6,9],[22,38],[6,24]],"#b0b0b1",1.3);
          line([[18,38],[24,38]],cream,1.6);
        } else {
          line([[6,4],[8,24],[6,28]],"#66676a",1.5);
        }
        ctx.restore();
      }
      for(const j of [-1,1,0]){
        ctx.save();ctx.translate(5*j,29-Math.abs(j)*1.5);
        shape("M-1.6 0L-3.1 7H3.1L1.6 0Z","#353638");
        line([[-1,1],[-2,6]],"#939396",.8);
        rect(-2.8,6,5.6,1,"#98999b");
        ctx.restore();
      }
      ctx.restore();
    }
    body();
    if(turn>0 && turn<1) {
      ctx.beginPath();
      ctx.ellipse(0,-29*projection,7,7*Math.sin(turn*Math.PI),0,0,2*Math.PI);
      ctx.fillStyle=metal;ctx.fill();
    }
    ctx.restore();
  }

  // 把不随时间改变的灰阶地景缓存一次，录屏时不必每帧重画细节。
  const backdrop=document.createElement("canvas");
  function landscape() {
    if(backdrop.width!==trail.width || backdrop.height!==trail.height) {
      backdrop.width=trail.width;backdrop.height=trail.height;
      const g=backdrop.getContext("2d");
      g.setTransform(ctx.getTransform());
      const rect=(x,y,w,h,c)=>{g.fillStyle=c;g.fillRect(x,y,w,h)};
      const path=(p,c)=>{g.fillStyle=c;g.fill(new Path2D(p))};
      const beam=(x,y,u,v,c,width=.6)=>{
        g.beginPath();g.moveTo(x,y);g.lineTo(u,v);g.strokeStyle=c;g.lineWidth=width;g.stroke();
      };
      const sky=g.createLinearGradient(0,0,0,398);
      sky.addColorStop(0,"#040405");sky.addColorStop(.55,"#060608");
      sky.addColorStop(.84,"#101012");sky.addColorStop(1,"#323235");
      rect(-40,-20,680,418,sky);
      // 远处的地形和低矮建筑使用固定纹理，暂停和跳转时保持一致。
      let seed=123;
      const noise=()=>{seed=(seed*16807)%2147483647;return seed/2147483647};
      for(let x=-32;x<630;x+=.5){
        const ridge=390-3*Math.sin(x/47)-1.4*Math.cos(x/25)+1.2*noise();
        rect(x,ridge,.65,398-ridge,"#515155");
        rect(x,ridge+1,.65,397-ridge,"rgba(0,0,0,"+(.3+.48*noise())+")");
        rect(x,394+noise()*3,.8,1,noise()<.8?"#151516":"#909091");
      }
      for(let i=0;i<60;i++){
        const x=noise()*640-20,y=388+noise()*6;
        rect(x,y,2+noise()*8,396-y,"#1b1b1d");
        rect(x,y,2+noise()*3,.8,"#9d9da0");
      }
      if(launch>=0){
        path("M28 397L68 386H133L163 397Z","#626264");
        path("M55 397L76 386H129L142 397Z","#252528");
        rect(71,384,58,4,"#9f9fa0");rect(89,387,33,10,"#101012");
        rect(69,329,12,55,"#101012");
        for(let k=0;k<8;k++){
          const y=328+7*k;
          beam(69,y,81,y+7,"#77787a");beam(81,y,69,y+7,"#535458");
          rect(67,y,16,1.2,"#828386");
        }
        for(const x of [68,71,79,81])rect(x,324,1,60,"#78787b");
        rect(74,307,1,21,"#a6a6a6");rect(71,318,7,5,"#67676a");
        rect(77,330,16,2,"#86868a");rect(76,362,14,2,"#626268");
        for(const x of [43,53,138,150])rect(x,368+noise()*9,.8,20,"#a1a1a3");
      }
      // 目标建筑的门、立面板缝、附楼和屋顶平台。
      rect(444,375,116,21,"#525256");
      rect(461,347,74,49,"#828284");rect(466,344,63,3,"#aaa9a8");
      path("M535 347L548 354V395H535Z","#37373b");
      for(let i=0;i<74;i+=2)rect(461+i,348,.65,48,"#626266");
      for(const x of [471,504]){
        rect(x,358,22,38,"#242428");rect(x+3,360,16,36,"#494a4d");
        for(let j=362;j<396;j+=3)rect(x+3,j,16,.55,"#66676a");
        rect(x+11,360,.7,36,"#2b2c2e");
      }
      rect(451,367,14,28,"#969696");rect(432,383,30,12,"#393a3b");
      rect(533,360,17,35,"#5a5a5d");rect(550,379,24,16,"#939395");
      for(let i=0;i<20;i++)rect(430+noise()*143,392+noise()*4,2,1.2,"#d4d4d6");
      rect(-40,397,680,1,"#77777a");rect(-40,398,680,1.5,"#212125");
      for(let i=0;i<420;i++)rect(noise()*680-40,399+noise()*5,noise()*12,.4,"#37373a88");
    }
    ctx.save();ctx.resetTransform();ctx.drawImage(backdrop,0,0);ctx.restore();
  }
  // 使用真实事件定时，给短暂的转向、修正和最后进近留出可见的空间。
  const stops=[[0,launch<0?.55:0]];
  function knot(i,u) {
    const [t,p]=stops.at(-1);
    if(i>=0 && times[i]>t && u>p) stops.push([times[i],u]);
  }
  knot(launch,.001);
  knot(coast,.235);
  knot(firstOf("correction_align"),.403);
  knot(correction,.464);
  knot(peak,.5);
  knot(descent,.55);
  knot(burn,.758);knot(alignStart,.902);knot(approach,.951);
  knot(touchdown,1);
  function progress() {
    for(let i=1;i<stops.length;i++) {
      const [a,p]=stops[i-1],[b,q]=stops[i];
      if(time<=b) return mix(p,q,(time-a)/(b-a));
    }
    const [start,u]=stops.at(-1);
    if(touchdown>=0 || duration===start) return u;
    // 中途停止的任务不画成已到达目标。
    return mix(u,Math.min(.988,u+.12),(time-start)/(duration-start));
  }
  function profile(s) {
    landscape();
    if(launch>=0)text("发射台",105,420,17,cream);
    const landed=s.phase==="touchdown_shutdown";
    text(landed?"接地关机":"目标点",499,420,17,landed?aqua:cream,"center",landed);
    // 两段半椭圆在最高点具有相同的水平切线。角度由同一个参数方程求导，
    // 不依赖相邻播放帧，暂停、跳转和不同帧率下箭体朝向相同。
    const height=u=>u<.5?264:224;
    const point=u=>[302-197*Math.cos(Math.PI*u),82+height(u)*(1-Math.sin(Math.PI*u))];
    const u=progress(), start=stops[0][1], flown=[],future=[];
    for(let i=0;i<=150;i++){
      flown.push(point(mix(start,u,i/150)));
      future.push(point(mix(u,1,i/150)));
    }
    line(future,"#d39861",1.65,[5,6]);line(flown,"#c6c6c9",2.4);
    const top=correction>=0?correction:peak;
    const marks=[[coast,.235,"上升关机",1],[top,.5,correction>=0?"高空修正":"最高点",0],
      [burn,.758,"着陆点火",-1],[alignStart,.902,names.alignment,-1],
      [approach,.951,names.final_descent,-1]];
    for (const [i,z,label,side] of marks){
      if(i<0||(!side && (launch<0||peak===last&&correction<0)))continue;
      const [x,y]=point(z);
      const active=side ? i<=index && (data.phase[i]===s.phase) :
        s.phase==="correction_align" || s.phase==="correction_burn";
      const color=active?aqua:i<=index?cream:dim;
      dot(x,y,5,"#050507",true);dot(x,y,5,color);
      if(side){
        line([[x+side*9,y],[x+side*28,y]],color);
        text(label,x+side*35,y,18,color,side>0?"left":"right",active);
      }else {
        line([[x,y-10],[x,y-37]],color);
        text(label,x,y-54,18,color,"center",active);
      }
    }
    if(s.phase==="launch_ascent" && finite(s.apex)) {
      text("当前高度",290,226,17,dim);
      text(metres(s.alt??s.height),290,254,25,cream,"center",true);
    }
    if(finite(s.miss) && ["terminal_coast","correction_align","correction_burn","ballistic_descent"].includes(s.phase)){
      // 两个点共用一把距离尺，显示预测误差和实际距离，不能将连线当作弹道。
      const span=Math.max(1,startRange,s.miss,s.range,initialMiss)*1.06;
      const x=d=>455-305*d/span;
      const ruler=(y,label,d,color)=>{
        if(!finite(d))return;
        text(label,155,y-20,16,dim,"left");text(metres(d,1),455,y-20,18,color,"right",true);
        line([[150,y],[455,y]],"#62676d",1.3);
        line([[150,y-4],[150,y+4]],"#62676d",1.2);
        line([[x(d),y],[455,y]],color,2);
        dot(x(d),y,5,color,true);
        line([[455,y-5],[455,y+5]],color,2);
      };
      ruler(220,"当前水平距离",s.range,cream);
      ruler(338,"无动力预测偏差",s.miss,orange);
    }
    text("阶段示意 · 非等比例",298,419,14,dim);
    const theta=Math.PI*u;
    const angle=Math.atan2(197*Math.sin(theta),height(u)*Math.cos(theta));
    rocket(...point(u),angle,s);
  }
  function overhead(s) {
    if(s.range===null){profile(s);return}
    const landed=s.phase==="touchdown_shutdown";
    const extent=s.viewRadius;
    const scale=151/extent;
    const x=300+s.east*scale, y=210-s.north*scale;
    text("北 ↑",300,22,16);text("东 →",520,210,16);
    for(let r=1;r<=4;r++)dot(300,210,r*40,"#292d33");
    line([[120,210],[480,210]],"#464b51",1,[4,6]);
    line([[300,44],[300,376]],"#464b51",1,[4,6]);
    const tolerance=Math.min(4,data.radius/2);
    for(const [r,color,label,y] of [[data.radius,aqua,"目标圈 ",26],[tolerance,orange,"对点圈 ",50]]){
      const pixels=r*scale;
      ctx.globalAlpha=clamp(Math.min((pixels-5)/10,(165-pixels)/22),0,1);
      if(ctx.globalAlpha>0){
        dot(300,210,pixels,color);
        text(label+metres(r,1),580,y,15,color,"right");
      }
      ctx.globalAlpha=1;
    }
    // 接地关机后只保留落点和目标，回拖到下降阶段时恢复最近 12 秒的轨迹。
    if(!landed) {
      ctx.save();ctx.beginPath();ctx.arc(300,210,165,0,Math.PI*2);ctx.clip();
      const path=[];
      for(let j=index;j>=0 && times[j]>=time-12;j--){
        if(!finite(data.east[j])||!finite(data.north[j]))break;
        path.push([300+data.east[j]*scale,210-data.north[j]*scale]);
      }
      line([[x,y],...path],aqua,2.2);
      ctx.restore();
    }
    dot(300,210,7,orange);dot(300,210,2,orange,true);
    if(s.miss!==null && s.miss<extent && !landed){
      const px=300+s.predEast*scale,py=210-s.predNorth*scale;
      line([[px-6,py-6],[px+6,py+6]],orange,2);
      line([[px+6,py-6],[px-6,py+6]],orange,2);
    }
    dot(x,y,10,"#07080a",true);dot(x,y,7,cream,true);
    if(s.horizontal>.05 && !landed) {
      ctx.save();ctx.translate(x,y);ctx.rotate(Math.atan2(-s.vn,s.ve));
      line([[10,0],[36,0],[28,-5],[36,0],[28,5]],"#8decaf",2.5);
      ctx.restore();
    }
    // 标尺保留整刻度，长度跟随镜头连续变化。两档在不同高度交接，避免数字逐帧跳动。
    const ruler=(metresPerBar,y)=>{
      const length=metresPerBar*scale;
      if(length<=14 || length>=120)return;
      ctx.globalAlpha=clamp(Math.min((length-14)/6,(120-length)/30),0,1);
      line([[20,y-6],[20,y],[20+length,y],[20+length,y-6]],dim,1.8);
      const label=metres(metresPerBar,metresPerBar<1?1:0);
      text(label,20,y-22,15,cream,"left");
      ctx.globalAlpha=1;
    };
    for(let d=.5,k=0;d<extent;k++){
      ruler(d,k%2?316:370);
      d*=k%3===0?4:5;
    }
    text(landed?"● 实际落点":"● 当前位置",110,412,16,cream);
    text(s.miss!==null && s.miss<extent && !landed?"◎ 目标   × 无动力预测":"◎ 目标",300,412,16,orange);
    if(s.horizontal>.05 && !landed)text("→ 速度方向",504,412,16,"#8decaf");
    text("俯视 · 自动缩放",94,26,15);
  }
  // 模块图表示数据流。由控制循环的分支选择高亮，CSV 本身不记录函数调用栈。
  let modulesVisible=false;
  function moduleDiagram(s) {
    const active=!!s.calc, landing=isLanding(s.phase);
    const powered=landing || s.phase==="launch_ascent" || s.phase==="correction_burn";
    const muted="#89929c", idle="#363c42", wire="#528390";
    text("程序模块",29,30,19,cream,"left",true);
    for (const [x,color,label] of [[255,orange,"当前公式"],[375,aqua,"参与运行"],[495,muted,"未调用"]]) {
      dot(x,30,4,color,true);text(label,x+12,30,15,color,"left");
    }
    // 方框依次展示入口与调度、预测与决策、控制与执行。回线是下一次采样的遥测。
    const left=111, mid=307, right=501, top=92, center=202, bottom=312, w=82,h=34;
    function link(points,on=true,both=false) {
      const color=active && on?wire:idle;
      line(points,color,1.5);
      function arrow([x,y],[a,b]) {
        ctx.save();ctx.translate(x,y);ctx.rotate(Math.atan2(y-b,x-a));
        line([[-7,-4],[0,0],[-7,4]],color,1.7);
        ctx.restore();
      }
      arrow(points.at(-1),points.at(-2));
      if(both)arrow(points[0],points[1]);
    }
    link([[left+w,top],[mid-w,top]],false);
    link([[mid+w,top],[right-w,top]]);
    link([[mid,top+h],[mid,center-h]]);
    link([[left+w,center],[mid-w,center]],true,true);
    link([[mid+w,center],[right-w,center]],true,true);
    link([[mid,center+h],[mid,bottom-h]],!powered);
    link([[mid+42,center+h],[mid+42,257],[right,257],[right,bottom-h]],powered);
    link([[right-w,bottom],[mid+w,bottom]],powered);
    link([[mid-w,bottom],[left+w,bottom]]);
    link([[left,bottom-h],[left,257],[15,257],[15,147],[mid-42,147],[mid-42,top+h]]);
    text("遥测",150,135,13,dim);
    function node(x,y,key,role,on=true) {
      const focus=s.calc?.source===key, enabled=active && on;
      const color=focus?orange:enabled?aqua:muted;
      ctx.beginPath();ctx.roundRect(x-w,y-h,2*w,2*h,6);
      ctx.fillStyle=focus?"#302013":enabled?"#0c191e":"#0e1013";ctx.fill();
      ctx.strokeStyle=focus?orange:enabled?wire:idle;ctx.lineWidth=focus?2:1.2;ctx.stroke();
      if(key==="interface") {
        text("krpc_interface.py",x,y-19,15,color,"center",true);
        text("或 simulator.py",x,y-1,15,color);
      } else text(key+".py",x,y-12,16,color,"center",true);
      text(role,x,y+(key==="interface"?19:13),16,focus?"#ffd1a0":enabled?cream:muted);
    }
    node(left,top,"__main__","启动任务",false);
    node(mid,top,"runtime",s.phase==="touchdown_shutdown"?"评估着陆结果":"调度控制循环");
    node(right,top,"recorder","写入飞行日志");
    node(left,center,"model","推演弹道与制动");
    node(mid,center,"guidance",landing?"规划目标竖速":s.phase==="ballistic_descent"?"计算制动余量":"预测顶点与落点");
    node(right,center,"state_machine",s.phase==="alignment"?"检查对点条件":
      s.phase==="ballistic_descent" || s.phase==="correction_align"?"检查点火条件":
      s.phase==="launch_ascent" || s.cutoff?"检查关机条件":s.phase==="terminal_coast"?"判断是否修正":"判定飞行阶段");
    node(right,bottom,"controller",!powered?"无推力需求":s.phase==="launch_ascent"?"请求全推力":
      s.phase==="correction_burn"?"计算修正推力":s.phase==="alignment"?"计算目标横速":
      s.phase==="final_descent"?"修正竖速误差":"跟踪横速与竖速",powered);
    node(mid,bottom,"actuator",s.phase==="touchdown_shutdown"?"关闭发动机":
      powered?"限制油门与姿态":s.phase==="correction_align"?"RCS 转向":"关油门并调姿");
    node(left,bottom,"interface","执行控制指令");
    line([[29,370],[583,370]],"#30353a");
    text("离线回放",29,400,16,dim,"left");
    text("CSV",172,400,16,cream);
    link([[209,400],[254,400]],false);
    text("replay.py",315,400,17,cream);
    link([[378,400],[423,400]],false);
    text("replay.html",503,400,17,cream);
  }
  function draw(s) {
    const w=trail.clientWidth,h=trail.clientHeight;
    if(!w||!h)return;
    const ratio=exporting?1:Math.max(1,window.devicePixelRatio || 1);
    const W=Math.round(w*ratio),H=Math.round(h*ratio);
    if(trail.width!==W||trail.height!==H){trail.width=W;trail.height=H}
    const scale=Math.min(W/600,H/440);
    ctx.setTransform(scale,0,0,scale,(W-600*scale)/2,(H-440*scale)/2);
    ctx.clearRect(-600,-440,1800,1320);
    if(modulesVisible){moduleDiagram(s);return}
    const autoPlan=s.phase==="alignment" || s.phase==="final_descent" || s.phase==="touchdown_shutdown" ||
      (s.phase==="landing_burn" && finite(s.leg) && s.leg<=100);
    if($("view").value==="plan" || ($("view").value==="auto" && autoPlan))overhead(s);
    else profile(s);
  }
  // 游戏录像只通过浏览器本地对象 URL 加载。同步点之间线性映射，两端沿用最近的时间偏移。
  const film=$("film"), anchors=[];
  let url=null, exporting=false;
  function videoAt(t) {
    return mapReplayTime(anchors,t,"log","video");
  }
  function syncMovie(force) {
    const enabled=$("format").value==="split" && !analysis && finite(film.duration);
    film.controls=enabled && !playing && !document.body.classList.contains("clean");
    if(!enabled){film.pause();return}
    const {pos,slope}=videoAt(time);
    const target=clamp(pos,0,film.duration);
    if(force || (!film.seeking && Math.abs(film.currentTime-target)>.1))film.currentTime=target;
    if(!playing || pos<0 || pos>=film.duration){film.pause();return}
    const r=clamp(rate*slope,.1,16);
    if(Math.abs(film.playbackRate-r)>.0001)film.playbackRate=r;
    if(film.paused)film.play().catch(e=>{
      if(e.name!=="AbortError")put($("sync-info"),"浏览器无法播放录像，请检查编码。");
    });
  }
  function listAnchors(){
    put($("sync-info"),anchors.length?anchors.map(a=>"日志 "+clock(a.log)+" ↔ 录像 "+clock(a.video)).join("　"):"未设同步点，按相同时间播放。");
    updateExport();
  }
  function videoReady(ready) {
    $("export-video").disabled=true;
    put($("export-info"),"");
    $("format").querySelector('[value="split"]').disabled=!ready;
    for(const key of ["align","reset","remove"])$(key).disabled=!ready;
    anchors.length=0;
    $("format").value=ready?"split":"wide";format();
    if(ready)listAnchors();else put($("sync-info"),"");
  }
  function removeVideo(){
    pause();film.removeAttribute("src");film.load();
    if(url)URL.revokeObjectURL(url);
    url=null;videoReady(false);
  }
  $("remove").onclick=()=>{removeVideo();$("file").value=""};
  $("file").onchange=()=>{
    const file=$("file").files[0];
    if(!file)return;
    removeVideo();
    url=URL.createObjectURL(file);film.src=url;
  };
  film.onloadedmetadata=()=>videoReady(true);
  film.onerror=()=>{videoReady(false);put($("sync-info"),"无法读取录像，请使用浏览器支持的视频格式。")};
  $("align").onclick=()=>{
    if(playing){pause();return}
    film.pause();
    const points=anchors.filter(a=>Math.abs(a.log-time)>.001);
    points.push({log:time,video:film.currentTime});
    points.sort((a,b)=>a.log-b.log);
    if(points.some((p,i)=>i && p.video<=points[i-1].video)){
      put($("sync-info"),"同步点时间顺序冲突，请调整录像位置或清除同步点。");return;
    }
    anchors.splice(0,anchors.length,...points);listAnchors();
  };
  $("reset").onclick=()=>{anchors.length=0;listAnchors();syncMovie(true)};
  $("contain").onchange=()=>film.classList.toggle("contain",$("contain").checked);

  function updateExport(){
    const whole=$("export-range").value==="whole";
    const start=Math.max(0,videoAt(0).pos), finish=Math.min(film.duration,videoAt(duration).pos);
    const end=Math.min(film.duration,videoAt(duration).pos+1);
    const valid=finite(film.duration) && finish>start && duration>0;
    $("export-video").disabled=!valid;
    put($("export-info"),valid ?
      "录像 "+clock(whole?0:start)+" 至 "+clock(whole?film.duration:end)+
      (whole?" · 日志范围之外保持首尾读数":"") :
      (url?"录像和日志没有可导出的重叠时段，请检查同步点。":""));
    return whole?{start:0,end:film.duration}:{start,end};
  }
  $("export-range").onchange=updateExport;
  $("export-video").onclick=async()=>{
    if(exporting || !url)return;
    const range=updateExport();
    if($("export-video").disabled)return;
    const saved={time,index,format:$("format").value,filmTime:film.currentTime};
    pause();exporting=true;
    const screen=$("screen");
    try {
      screen.className="split exporting";
      const message=await exportReplayVideo({
        file:$("file").files[0],...range,fps:+$("export-fps").value,
        audio:$("export-audio").checked,contain:$("contain").checked,
        renderPanel(videoTime){
          time=clamp(mapReplayTime(anchors,videoTime,"video","log").pos,0,duration);
          index=indexAt(time);
          const s=sample(time,index);
          instruments(s);draw(s);
        }
      });
      put($("export-info"),message);
    } catch(error) {
      put($("export-info"),error.name==="AbortError"?"已取消导出。":"导出失败 · "+error.message);
    } finally {
      exporting=false;
      screen.className=saved.format;
      seek(saved.time,saved.index);
      if(url && finite(saved.filmTime))film.currentTime=saved.filmTime;
    }
  };

  // 工程分析与演示共用时间轴，避免在录屏时重绘隐藏的三维图。
  const track=$("trajectory"), telemetry=$("telemetry");
  function plot(force) {
    const now=performance.now();
    if(!track.data || !telemetry.data || !window.Plotly)return;
    if(!force && (lastPlot===index || now-lastPaint<120))return;
    lastPlot=index;lastPaint=now;
    const path=track.data[0], [t,phase,reason,status,margin]=path.customdata[index];
    $("sample-info").innerHTML=[phase,reason==="hold"?"":reason,status,"制动余量 "+margin].filter(Boolean).join(" · ");
    Plotly.restyle(track,{x:[[path.x[index]]],y:[[path.y[index]]],z:[[path.z[index]]]},[1]);
    Plotly.relayout(telemetry,{"shapes[0].x0":t,"shapes[0].x1":t});
  }
  function render(force=false) {
    $("sample").value=time;
    put($("clock"),clock(time));
    $("sample").setAttribute("aria-valuetext",clock(time));
    const chapter=chapters.findLast(c=>c.i<=index);
    if(+$("jump").value!==chapter.i)$("jump").value=chapter.i;
    if(analysis)plot(force);
    else {
      const s=sample(time,index);instruments(s);draw(s);
    }
    $("prev").disabled=index===0;
    $("next").disabled=index===last;
    syncMovie(force);
  }
  function pause() {
    playing=false;cancelAnimationFrame(frame);film.pause();
    put($("play"),time>=duration?"重播":"播放");
    film.controls=!film.hidden && !document.body.classList.contains("clean");
  }
  function seek(t,i=null) {
    time=clamp(t,0,duration);index=i??indexAt(time);
    pause();render(true);
  }
  function select(i) {i=clamp(i,0,last);seek(times[i],i)}
  function step(now) {
    if(!playing)return;
    time=Math.min(duration,time+Math.max(0,now-previousWall)*rate/1000);
    previousWall=now;index=indexAt(time);
    if(time>=duration)pause();
    render(!playing);
    if(playing)frame=requestAnimationFrame(step);
  }
  function toggle() {
    if(!duration)return;
    if(playing){pause();if(analysis)plot(true);return}
    if(time>=duration)select(0);
    playing=true;previousWall=performance.now();
    put($("play"),"暂停");syncMovie(true);
    frame=requestAnimationFrame(step);
  }
  function format() {
    const type=$("format").value;
    $("screen").className=type;film.hidden=type!=="split";
    render(true);
  }
  function mode(engineering) {
    pause();analysis=engineering;
    document.body.classList.toggle("analysis",engineering);
    $("studio").hidden=engineering;$("analysis").hidden=!engineering;
    $("demo").setAttribute("aria-pressed",String(!engineering));
    $("engineering").setAttribute("aria-pressed",String(engineering));
    if(engineering && window.Plotly) {
      Plotly.Plots.resize(track);Plotly.Plots.resize(telemetry);
    }
    render(true);
  }
  function clean(on) {
    if(analysis)return;
    document.body.classList.toggle("clean",on);
    film.controls=!film.hidden&&!playing&&!on;
    if(on)document.activeElement?.blur();
  }
  async function fullscreen() {
    if(analysis)return;
    if(document.fullscreenElement){await document.exitFullscreen();return}
    clean(true);
    try {await document.documentElement.requestFullscreen()}
    catch {clean(false);put($("full"),"请按 F11，再按 H")}
  }
  $("clock").textContent=clock(0);$("end").textContent=clock(duration);
  put($("target"),data.target);
  $("sample").max=duration;$("sample").disabled=$("play").disabled=!duration;
  $("sample").oninput=()=>seek(+$("sample").value);
  $("jump").onchange=()=>{select(+$("jump").value);$("jump").blur()};
  $("prev").onclick=()=>select(index-1);$("next").onclick=()=>select(index+1);
  $("rate").onchange=()=>{rate=+$("rate").value;syncMovie(false);$("rate").blur()};
  $("play").onclick=toggle;
  $("engineering").onclick=()=>mode(true);$("demo").onclick=()=>mode(false);
  function showModules(on) {
    modulesVisible=on;
    $("modules").setAttribute("aria-pressed",String(on));
    draw(sample(time,index));
  }
  $("modules").onclick=()=>{showModules(!modulesVisible);$("modules").blur()};
  $("view").onchange=()=>{showModules(false);$("view").blur()};
  $("format").onchange=()=>{format();$("format").blur()};
  $("clean").onclick=()=>clean(true);$("full").onclick=fullscreen;
  const toggleChrome=()=>clean(!document.body.classList.contains("clean"));
  $("broadcast").ondblclick=toggleChrome;
  document.addEventListener("fullscreenchange",()=>clean(!!document.fullscreenElement),{signal});
  document.addEventListener("keydown",ev=>{
    if(exporting||ev.altKey||ev.ctrlKey||ev.metaKey || !(ev.target instanceof Element))return;
    const key=ev.key.toLowerCase();
    if(key==="escape")clean(false);
    if(ev.target.matches("video, input[type=file]"))return;
    if(key==="h")toggleChrome();
    else if(key==="m" && !analysis && !ev.repeat)showModules(!modulesVisible);
    else if(key==="f")fullscreen();
    else if(key===" " && !ev.target.matches("button,summary,select,input[type=checkbox]"))toggle();
    else if(key==="arrowleft" && !ev.target.matches("select"))select(index-1);
    else if(key==="arrowright" && !ev.target.matches("select"))select(index+1);
    else return;
    ev.preventDefault();
  },{signal});
  const observer=new ResizeObserver(()=>{if(!analysis)draw(sample(time,index))});
  observer.observe(trail);
  const clickTelemetry=({points})=>{if(points.length)select(points[0].pointNumber)};
  const clickTrack=({points})=>{if(points[0]?.curveNumber===0)select(points[0].pointNumber)};
  if(track.on && telemetry.on) {
    telemetry.on("plotly_click",clickTelemetry);
    track.on("plotly_click",clickTrack);
  }
  format();mode(data.analysis);
  return () => {
    pause();
    events.abort();
    observer.disconnect();
    telemetry.removeListener?.("plotly_click",clickTelemetry);
    track.removeListener?.("plotly_click",clickTrack);
    if(url){removeVideo();$("file").value=""}
  };
}
