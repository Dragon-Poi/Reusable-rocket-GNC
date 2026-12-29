// 同一条分段线性时间轴。预览由日志找视频，导出由视频找日志，保留原始音画时长。
function mapReplayTime(points,t,from,to) {
  if(!points.length)return {pos:t,slope:1};
  const next=points.findIndex(p=>p[from]>t);
  if(next<=0) {
    const p=next===0?points[0]:points.at(-1);
    return {pos:p[to]+t-p[from],slope:1};
  }
  const a=points[next-1],b=points[next];
  const slope=(b[to]-a[to])/(b[from]-a[from]);
  return {pos:a[to]+(t-a[from])*slope,slope};
}

// 在固定尺寸的分屏布局上读取排版。沿用网页的插值、公式、阶段图和目标刻线。
// 只绘制解说栏中已知的内容，不采集浏览器窗口或桌面。
function replayCompositor(canvas,contain) {
  const panel=document.getElementById("broadcast");
  const map=document.getElementById("map");
  const ctx=canvas.getContext("2d",{alpha:false});
  const rect=node=>node.getBoundingClientRect();
  const range=document.createRange();
  const walker=document.createTreeWalker(panel,NodeFilter.SHOW_TEXT);
  const meters=panel.querySelectorAll(".meter,.meter div,.meter i");
  const lines=panel.querySelectorAll(".mast,.foot,#calculation");
  const stripe=panel.querySelector(".mast b");
  const action=panel.querySelector("#action");
  const goals=panel.querySelectorAll("#reference,.goal");
  function fill(color,x,y,w,h){
    ctx.fillStyle=color;
    ctx.fillRect(Math.round(x),Math.round(y),Math.round(w),Math.round(h));
  }
  function textNodes(right){
    walker.currentNode=panel;
    while(walker.nextNode()){
      const node=walker.currentNode;
      if(!node.data.trim())continue;
      range.selectNodeContents(node);
      const box=range.getBoundingClientRect();
      if(!box.height)continue;
      const style=getComputedStyle(node.parentElement);
      ctx.font=style.fontWeight+" "+style.fontSize+" "+style.fontFamily;
      ctx.letterSpacing=style.letterSpacing==="normal"?"0px":style.letterSpacing;
      ctx.fillStyle=style.color;
      ctx.textBaseline="middle";
      const available=right-box.left-6;
      const width=node.parentElement.id==="target"?rect(node.parentElement).width:available;
      ctx.fillText(node.data,box.left,box.top+box.height/2,Math.max(1,width));
    }
  }
  return sample=>{
    const w=sample.displayWidth,h=sample.displayHeight;
    const scale=(contain?Math.min:Math.max)(1280/w,1080/h);
    ctx.save();
    fill("black",0,0,1920,1080);
    sample.draw(ctx,(1280-w*scale)/2,(1080-h*scale)/2,w*scale,h*scale);
    const origin=rect(panel);
    ctx.translate(1280-origin.left,-origin.top);
    fill("#08090b",origin.left,origin.top,640,1080);
    const mb=rect(map);
    fill("#050507",mb.left,mb.top,mb.width,mb.height);
    ctx.drawImage(map,mb.left,mb.top,mb.width,mb.height-1);
    fill("#30353a",mb.left,mb.bottom-1,mb.width,1);
    for(const node of lines){
      const box=rect(node);
      if(!box.height)continue;
      if(!node.classList.contains("mast"))fill("#30353a",box.left,box.top,box.width,1);
      if(!node.classList.contains("foot"))fill("#30353a",box.left,box.bottom-1,box.width,1);
    }
    const label=rect(stripe);
    fill("#89cddd",label.left,label.top,4,label.height);
    for(const node of meters){
      const box=rect(node);
      if(box.width)fill(getComputedStyle(node).backgroundColor,box.left,box.top,box.width,box.height);
    }
    for(const goal of goals){
      const box=rect(goal);
      if(!box.width||goal.classList.contains("observed"))continue;
      fill("white",box.left,box.top+box.height*.25,2,box.height*.5);
    }
    textNodes(origin.right);
    const arrow=rect(action);
    ctx.font="bold 23px 'Segoe UI',sans-serif";
    ctx.fillStyle="#89cddd";
    ctx.fillText("›",arrow.left,arrow.top+arrow.height/2);
    ctx.restore();
  };
}

async function exportReplayVideo({file,start,end,fps,audio,contain,renderPanel}) {
  const $=id=>document.getElementById(id);
  const dialog=$("export-dialog"),cancel=$("export-cancel");
  const progress=$("export-progress"),status=$("export-status");
  const preview=$("export-preview").getContext("2d");
  const canvas=document.createElement("canvas");
  canvas.width=1920;canvas.height=1080;
  const compose=replayCompositor(canvas,contain);
  const filename=file.name.replace(/\.[^.]+$/,"")+"-解说-"+fps+"fps.mp4";
  if(!window.VideoEncoder || !window.VideoDecoder || !window.Mediabunny)
    throw new Error("需要支持 WebCodecs 的桌面浏览器，请用新版 Chrome 或 Edge 打开。");
  const M=window.Mediabunny;
  const bitrate=fps===60?18000000:12000000;
  let input,writable,conversion,canceled=false;
  const cancelExport=()=>{
    canceled=true;
    cancel.disabled=true;
    status.textContent="正在取消…";
    if(conversion?.state==="executing")conversion.cancel().catch(()=>{});
  };
  const check=()=>{if(canceled)throw new DOMException("已取消导出","AbortError")};
  cancel.onclick=cancelExport;
  dialog.oncancel=ev=>{ev.preventDefault();cancelExport()};
  cancel.disabled=false;
  progress.value=0;
  status.textContent="正在准备录像和编码器…";
  preview.clearRect(0,0,480,270);
  dialog.showModal();
  try {
    // 支持文件选择器时分块写入临时文件，成功后才提交。取消不会留下半段视频。
    let target,handle;
    if(window.showSaveFilePicker){
      try {
        handle=await window.showSaveFilePicker({suggestedName:filename,
          types:[{description:"MP4 视频",accept:{"video/mp4":[".mp4"]}}]});
      } catch(error) {
        // 部分本地页面不允许调用文件选择器。用户主动取消时不触发下载。
        if(error.name!=="SecurityError")throw error;
      }
    }
    if(handle){
      if(handle.name.toLowerCase()===file.name.toLowerCase())
        throw new Error("请另选文件名，避免覆盖导入的录像。");
      check();
      writable=await handle.createWritable();
      target=new M.StreamTarget(new WritableStream({
        write:chunk=>writable.write(chunk)
      }),{chunked:true,chunkSize:4*1024*1024});
    } else {
      if((end-start)*bitrate/8>600*1024*1024)
        throw new Error("本浏览器只能在内存中保存，长录像请用桌面 Chrome 或 Edge 直接写入文件。");
      target=new M.BufferTarget();
    }
    input=new M.Input({source:new M.BlobSource(file),formats:M.ALL_FORMATS});
    const video=await input.getPrimaryVideoTrack();
    if(!video)throw new Error("未找到可读取的视频轨道。");
    const sound=audio && await input.getPrimaryAudioTrack();
    const output=new M.Output({format:new M.Mp4OutputFormat({fastStart:false}),target});
    let lastPreview=-Infinity,frames=0;
    await document.fonts.ready;
    check();
    conversion=await M.Conversion.init({
      input,output,tracks:"primary",trim:{start,end},showWarnings:false,
      copy:{mode:"preferred",boundaryPolicy:"shrink",boundaryTolerance:.05},
      audio:sound?{codec:"aac"}:{discard:true},
      video:{
        codec:"avc",bitrate,frameRate:fps,keyFrameInterval:1,
        processedWidth:1920,processedHeight:1080,
        process(sample){
          // 转码器已将裁剪后的时间戳归零。映射前恢复录像的绝对时间。
          const pos=start+sample.timestamp;
          renderPanel(pos);
          compose(sample);
          frames++;
          const now=performance.now();
          if(now-lastPreview>180){
            lastPreview=now;
            preview.drawImage(canvas,0,0,480,270);
            progress.value=Math.min(.99,sample.timestamp/(end-start));
            status.textContent="合成中　"+Math.floor(progress.value*100)+"%　·　"+frames+" 帧";
          }
          return canvas;
        }
      }
    });
    check();
    if(!conversion.utilizedTracks.some(t=>t.isVideoTrack()))
      throw new Error("无法解码录像或编码 H.264，请用新版 Chrome / Edge 和 H.264 录像重试。");
    if(sound && !conversion.utilizedTracks.some(t=>t.isAudioTrack()))
      throw new Error("无法处理原声。可使用 AAC 音轨的录像，或取消勾选「保留原声」。");
    await conversion.execute();
    check();
    if(!frames)throw new Error("选定时段没有解码出视频帧，请检查同步点。");
    progress.value=1;
    cancel.disabled=true;
    status.textContent="正在保存…";
    if(writable){
      await writable.close();
      writable=null;
    } else {
      const link=document.createElement("a");
      link.href=URL.createObjectURL(new Blob([target.buffer],{type:"video/mp4"}));
      link.download=filename;
      link.click();
      setTimeout(()=>URL.revokeObjectURL(link.href),60000);
    }
    return "已导出 MP4 · "+frames+" 帧 · "+(sound?"含原声":audio?"原片无音轨":"静音")+
      " · "+(handle?.name??filename);
  } catch(error) {
    check();
    throw error;
  } finally {
    if(writable)await writable.abort().catch(()=>{});
    input?.dispose();
    dialog.close();
    cancel.onclick=dialog.oncancel=null;
  }
}
