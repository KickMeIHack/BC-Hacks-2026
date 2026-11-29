
    
  
const $ = id => document.getElementById(id);
const canvas = $("arena");
const ctx = canvas.getContext("2d");
const W = canvas.width, H = canvas.height;
const actions=["Shoot","Move","Wait"];
const scenes=[
  {choice:0,duration:1200},
  {choice:0,duration:1200},
  {choice:1,duration:3000},
  {choice:0,duration:1200},
  {choice:2,duration:950}
];
const introTime=2300, lookTime=2100, reviewTime=2700, selectionTime=750, revealTime=1800;
const firstStop=[335,435], secondStop=[695,420];
const tween=(a,b,t)=>a+(b-a)*t;
let stage=0,phase="ready",elapsed=0,last=0,mascot=null,paused=false,visualTime=0;
const enemySprites=[null,null,null];
const defaultEnemyFiles=["bc hacks enemy2.png","bc hacks enemy1.png","bc hacks enemy1.png"];
defaultEnemyFiles.forEach((src,i)=>{
  const img=new Image();
  img.onload=()=>{if(!enemySprites[i])enemySprites[i]=img};
  img.src=src;
});
const rand=(()=>{let seed=94813;return ()=>{seed=(seed*1664525+1013904223)>>>0;return seed/4294967296;};})();
const tiles=[];
for(let y=0;y<H;y+=24)for(let x=0;x<W;x+=24)tiles.push({x,y,c:["#23372b","#263b2e","#263a2d","#2b3d2e","#293b2d"][Math.floor(rand()*5)],speck:rand()<.25});
const rocks=[[205,145,100,75],[540,185,130,100],[810,375,80,90]];
const defaultMascot=new Image();defaultMascot.onload=()=>{if(!mascot)mascot=defaultMascot};defaultMascot.src="mascot.png";
function rect(x,y,w,h,fill){ctx.fillStyle=fill;ctx.fillRect(x,y,w,h)}
function circle(x,y,r,fill){ctx.fillStyle=fill;ctx.beginPath();ctx.arc(x,y,r,0,Math.PI*2);ctx.fill()}
const explosionImage=new Image();
explosionImage.src="explosion.png";
function drawExplosion(x,y,time,size){
  const frame=Math.floor(time/100);
  if(frame<0||frame>=17||!explosionImage.naturalWidth)return;
  const w=size*142/200;
  ctx.drawImage(explosionImage,frame%5*142,Math.floor(frame/5)*200,142,200,x-w/2,y-size/2,w,size);
}
function draw(){
  for(const tile of tiles){rect(tile.x,tile.y,24,24,tile.c);if(tile.speck)rect(tile.x+7,tile.y+11,3,4,"#3c5237")}
  for(let x=0;x<W;x+=48)rect(x,0,1,H,"#ffffff07");
  for(let y=0;y<H;y+=48)rect(0,y,W,1,"#ffffff07");
  const progress=phase==="effect"?Math.min(1,elapsed/scenes[stage].duration):0;
  for(const [x,y,w,h] of rocks){rect(x+5,y+9,w,h,"#15251c");rect(x,y,w,h,"#50604b");rect(x+4,y+4,w-8,h-8,"#64705b");rect(x+7,y+8,w-14,7,"#75836b");rect(x+w-16,y+19,8,h-26,"#4b5848")}
  function marker(x,y,type){
    const scale=[1.65,1,1][type-1];
    const t=visualTime/1000;
    const settle=(type===1&&stage===0||type===3&&stage===1)?phase==="selected"?1-Math.min(1,elapsed/selectionTime):phase==="effect"?0:1:1;
    const dx=(type===1?Math.sin(t*2.9)*40:type===3?Math.sin(t*3.5+1.2)*35:0)*settle;
    const dy=type===3?Math.sin(t*2.8)*9*settle:0;
    ctx.save();ctx.translate(x+dx,y+dy);ctx.scale(scale,scale);
    const sprite=enemySprites[type-1];
    if(sprite){const fit=Math.min(56/sprite.width,56/sprite.height),w=sprite.width*fit,h=sprite.height*fit;ctx.drawImage(sprite,-w/2,-h/2,w,h)}
    else{rect(-28,-22,56,56,"#161a18");rect(-28,-28,56,56,["#ed5869","#ca4567","#e57a62"][type-1]);rect(-23,-23,46,9,"#ffbeb0");if(type===1){rect(-19,-6,38,8,"#702e43");rect(-19,8,38,8,"#702e43")}else{circle(0,3,15,"#6a304e");circle(0,3,7,"#ffd1de")}}
    ctx.restore();
  }
  const firstCleared=stage>0||stage===0&&(phase==="reveal"||phase==="effect"&&progress>=.68);
  const smallCleared=stage>1||stage===1&&(phase==="reveal"||phase==="effect"&&progress>=.68);
  const secondCleared=stage>3||stage===3&&(phase==="reveal"||phase==="effect"&&progress>=.68);
  if(!firstCleared)marker(440,305,1);
  if(!smallCleared)marker(230,535,3);
  if(!secondCleared)marker(710,235,2);
  let x=firstStop[0],y=firstStop[1];
  if(phase==="ready"||phase==="intro"){const q=phase==="ready"?0:Math.min(1,elapsed/introTime);x=tween(140,firstStop[0],q);y=tween(435,firstStop[1],q)}
  else if(stage===2&&phase==="effect"){x=tween(firstStop[0],secondStop[0],progress);y=tween(firstStop[1],secondStop[1],progress)+Math.sin(progress*Math.PI)*38}
  else if(stage>2||stage===2&&phase==="reveal"){[x,y]=secondStop}
  const movingRight=phase==="intro"||stage===2&&phase==="effect";
  const flip=movingRight||phase==="look"&&Math.floor(elapsed/350)%2===1?-1:1;
  circle(x,y+27,32,"#14241d99");
  ctx.save();ctx.translate(x,y);ctx.scale(flip,1);
  if(mascot){const scale=Math.min(77/mascot.width,77/mascot.height),w=mascot.width*scale,h=mascot.height*scale;ctx.drawImage(mascot,-w/2,-h/2,w,h)}else{rect(-15,-14,30,30,"#122824");rect(-13,-16,26,27,"#d8f9b9");rect(-10,-11,20,15,"#466d51");rect(-8,-8,5,6,"#d7ff93");rect(3,-8,5,6,"#d7ff93");rect(-4,4,8,3,"#bee781");rect(-2,-21,4,5,"#d8f9b9");rect(-5,-23,10,3,"#c5f87c")}
  ctx.restore();
  if((phase==="effect"||phase==="reveal")&&(stage===0||stage===1||stage===3)){
    const frames=[[[335,435],[440,305]],[[335,435],[230,535]],null,[[695,420],[710,235]]][stage];
    const [a,b]=frames;
    if(phase==="effect"&&progress<.68){const q=progress/.68,cx=tween(a[0],b[0],q),cy=tween(a[1],b[1],q);circle(cx,cy,9,"#b6f76f38");rect(cx-4,cy-4,8,8,"#e2ffb3")}else{
      const duration=scenes[stage].duration;
      const time=phase==="effect"?elapsed-duration*.68:duration*(1-.68)+elapsed;
      drawExplosion(b[0],b[1],time,stage===0?170:130);
    }
  }
}
function update(){$("play").textContent=phase==="ready"||paused?"▶ Play":"Ⅱ Pause";$("play").disabled=phase==="complete"}
function panel(){
  const scene=scenes[stage];
  if(phase==="ready")$("decisionBody").innerHTML='<div class="empty">Waiting for replay</div>';
  else if(phase==="intro")$("decisionBody").innerHTML='<div class="empty">Moving…</div>';
  else if(phase==="look")$("decisionBody").innerHTML='<div class="empty"><span>Looking around…</span></div>';
  else if(phase==="complete"){$("decisionBody").innerHTML='<h2>Replay complete</h2><button class="primary next" id="again">↻ Play again</button>';$("again").addEventListener("click",()=>{reset();play()})}
  else{
    const chosen=phase!=="review";
    $("decisionBody").innerHTML='<div class="actions" aria-label="Scripted action choices">'+actions.map((name,i)=>'<div class="action'+(chosen?(i===scene.choice?' selected':' unselected'):'')+'"><strong>'+name+'</strong>'+(chosen&&i===scene.choice?'<span class="chosen-tag">✓ Selected</span>':'')+'</div>').join("")+'</div>';
  }
  update();
}
function setPhase(next){phase=next;elapsed=0;panel()}
function reset(){stage=0;paused=false;visualTime=0;$("overlay").hidden=false;setPhase("ready")}
function play(){if(phase==="ready"){$("overlay").hidden=true;setPhase("intro")}else if(phase!=="complete")paused=!paused;update()}
$("start").addEventListener("click",play);$("play").addEventListener("click",play);$("restart").addEventListener("click",reset);
$("mascot").addEventListener("change",event=>{const file=event.target.files[0];if(!file)return;if(file.size>5*1024*1024){$("mascotStatus").textContent="Too large";return}const url=URL.createObjectURL(file),img=new Image();img.onload=()=>{mascot=img;$("mascotStatus").textContent="Mascot ✓";$("mascotStatus").title=file.name;URL.revokeObjectURL(url)};img.onerror=()=>{$("mascotStatus").textContent="Invalid image";URL.revokeObjectURL(url)};img.src=url});
for(let i=0;i<enemySprites.length;i++){
  const input=$("enemy"+(i+1)),button=$("enemy"+(i+1)+"Status"),label=i===2?"Small enemy sprite":"Enemy "+(i+1)+" sprite";
  button.addEventListener("click",()=>input.click());
  input.addEventListener("change",()=>{
    const file=input.files[0];if(!file)return;
    input.value="";
    if(file.size>5*1024*1024){button.textContent="Too large";return}
    const url=URL.createObjectURL(file),img=new Image();
    img.onload=()=>{enemySprites[i]=img;button.textContent=label+" ✓";button.title=file.name;URL.revokeObjectURL(url)};
    img.onerror=()=>{button.textContent="Invalid image";URL.revokeObjectURL(url)};
    img.src=url;
  });
}
function loop(time){
  const dt=last?Math.max(0,time-last):0;last=time;
  if(!paused){
    if(phase!=="ready"&&phase!=="complete")visualTime+=dt;
    elapsed+=dt;
    if(phase==="intro"&&elapsed>=introTime)setPhase("look");
    else if(phase==="look"&&elapsed>=lookTime)setPhase("review");
    else if(phase==="review"&&elapsed>=reviewTime)setPhase("selected");
    else if(phase==="selected"&&elapsed>=selectionTime)setPhase("effect");
    else if(phase==="effect"&&elapsed>=scenes[stage].duration)setPhase("reveal");
    else if(phase==="reveal"&&elapsed>=revealTime){stage++;setPhase(stage===scenes.length?"complete":"look")}
  }
  draw();requestAnimationFrame(loop)
}
reset();requestAnimationFrame(loop);


