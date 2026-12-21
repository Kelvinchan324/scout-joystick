const fs=require('fs'), assert=require('node:assert/strict')
const {motion,renderMesh}=require('./view.js')
const data=new Float32Array(fs.readFileSync('assembly.bin').buffer)
const neutral=motion(0,0,0,0),tilt=motion(.2,.6,0,0)
assert.deepEqual(tilt[0],neutral[0])
assert.deepEqual(tilt[1],motion(.2,0,0,0)[1])
function point(m,p){return [0,4,8].map(i=>m[i]*p[0]+m[i+1]*p[1]+m[i+2]*p[2]+m[i+3])}
function near(a,b){assert(Math.hypot(...a.map((v,i)=>v-b[i]))<1e-7)}
near(point(tilt[1],[0,0,35.602]),[0,0,35.602])
near(point(tilt[1],[.003,0,62.204]),point(tilt[2],[.003,0,62.204]))
const html=fs.readFileSync('panel.html','utf8'),ids={},buttons=[]
function add(s){
 for(let [,id] of s.matchAll(/id="([^"]+)"/g))ids[id]={style:{},setAttribute(){},insertAdjacentHTML:(_,t)=>add(t)}
 for(let [,k] of s.matchAll(/data-k="(.)"/g))buttons.push({dataset:{k},classList:{toggle(){}}})
}
add(html)
const document={getElementById:id=>ids[id],querySelectorAll:()=>buttons},window={}
let pitch=0,roll=0,cadStatus='',draw=()=>{},setInterval=()=>{},fetch=()=>new Promise(()=>{})
const {render,nextCommand,connect}=eval('"use strict";'+html.split('<script>')[1].split('</script>')[0]+';({render,nextCommand,connect:id=>ticket=id})')
const s={build:'9.7',live:true,port:'demo',rows:{1:{p:42},2:{p:109}},zero:{1:42,2:109}}
render(s);assert.equal(pitch,0);assert.equal(roll,0)
const pixels=()=>renderMesh(data,motion(pitch,roll,-.8,-.31),520,420,1,126)
const base=pixels()
s.rows[1].p=4090;s.rows[2].p=-361
render(s);near([pitch,roll],[-48*Math.PI/2048,-470*Math.PI/2048])
const moved=pixels()
assert.notDeepEqual(base,moved)
render({build:'9.7',live:false});assert.equal(ids.grip.style.opacity,.35)
if(process.argv.includes('--preview')){
 const out=Buffer.alloc(1040*420*4)
 for(let y=0;y<420;y++)for(const [i,v] of [base,moved].entries())out.set(v.subarray(y*2080,(y+1)*2080),(y*2+i)*2080)
 fs.writeFileSync('pair.raw',out)
}
console.log('PASS: fixed base, nested axes, encoder wrap, negative ticks, loss of feedback, rendered motion')

const calls=[]
fetch=url=>{calls.push(url);return new Promise(()=>{})}
assert(!ids.arm&&!ids.safe&&!ids.maxOK)
ids.flip1.checked=true
ids.aim.getBoundingClientRect=()=>({left:0,top:0,width:200,height:200})
render({...s,ticket:'t1',armed:true});connect('t1')
ids.aim.onclick({clientX:160,clientY:20})
assert.equal('/'+nextCommand(),'/xy/t1/point/0.600000/0.800000/25')
ids.stop.onclick()
assert.equal(calls.pop(),'/stop')
render({...s,ticket:'t2',armed:true});connect('t2')
window.onkeydown({key:'ArrowUp',target:{},preventDefault(){}})
assert.equal('/'+nextCommand(),'/xy/t2/keys/0.000000/1.000000/25')
window.onkeyup({key:'ArrowUp'})
assert.equal(nextCommand(),'idle/t2')
console.log('PASS: independent pitch, diagonal click and arrow key release')
const profile={...s,rows:{1:{p:42},2:{p:109}},ranges:{1:[42,-303,266],2:[109,-748,748]},bounds:{1:[-42,239],2:[-109,673]}}
for(const [raw,percent] of [[109,0],[0,-15],[3831,-50],[-374+109,-50],[-639,-100],[483,50],[857,100]]){
 profile.rows[2].p=raw
 render(profile)
 assert.equal(ids.actualXY.textContent,'X '+percent+'%  Y 0%')
}
assert(!ids.cards)
console.log('PASS: measured physical travel, wraparound, signed roll and card removal')
for(const flip of [true,false]){
 ids.flip1.checked=flip
 profile.rows[2].p=109
 for(const [raw,percent] of [[175,50],[42,0],[-261,-100]]){
  profile.rows[1].p=raw
  render(profile)
  assert.equal(ids.actualXY.textContent,'X 0%  Y '+percent+'%')
  assert.equal(ids.actualDot.style.top,(50-percent/2)+'%')
 }
}
render({...profile,ticket:'t3',armed:true});connect('t3')
window.onkeydown({key:'w',target:{},preventDefault(){}})
assert.equal('/'+nextCommand(),'/xy/t3/keys/0.000000/1.000000/25')
window.onkeyup({key:'w'})
console.log('PASS: measured pitch up/down, CAD independence, W')
render({...s,build:undefined})
assert.equal(ids.status.textContent,'OLD SERVER')
assert.equal(ids.enable.disabled,true)
ids.disable.onclick()
assert.equal(calls.pop(),'/disable')
console.log('PASS: old server detected, torque disable available')
connect('t4')
ids.speed.value='80'
ids.speed.oninput()
assert.equal(ids.speedPct.textContent,'80%')
ids.home.onclick()
assert.equal(nextCommand(),'xy/t4/point/0.000000/0.000000/80')
assert.equal(ids.aimDot.style.top,'50%')
assert.equal(ids.aimDot.style.left,'50%')
console.log('PASS: speed slider and Home')
ids.aim.setPointerCapture=()=>{}
const drag=(x,y)=>({pointerId:2,button:0,clientX:x,clientY:y,preventDefault(){}})
ids.aim.onpointerdown(drag(100,100))
ids.aim.onpointermove(drag(140,169))
assert.equal(nextCommand(),'xy/t4/point/0.400000/-0.690000/80')
ids.aim.onpointermove(drag(100,250))
assert.equal(nextCommand(),'xy/t4/point/0.000000/-1.000000/80')
ids.aim.onpointerup(drag(150,100))
ids.aim.onpointermove(drag(120,150))
assert.equal(nextCommand(),'xy/t4/point/0.500000/0.000000/80')
console.log('PASS: pointer tracking, boundary clamp, release and hold')
