'use strict'
// All assembly coordinates in mm. Local roll is carried by the pitch cradle.
function motion(pitch,roll,yaw,elevation){
 const cp=Math.cos(pitch),sp=Math.sin(pitch),cr=Math.cos(roll),sr=Math.sin(roll)
 const cy=Math.cos(yaw),sy=Math.sin(yaw),ce=Math.cos(elevation),se=Math.sin(elevation)
 const a=-.01464,b=Math.sqrt(1-a*a)
 function point(g,x,y,z){
  if(g===2){
   x-=.003;z-=62.204
   const along=b*y+a*z,up=b*z-a*y
   const u=cr*up-sr*x
   x=.003+cr*x+sr*up;y=b*along-a*u;z=62.204+a*along+b*u
  }
  if(g){
   const h=z-35.602
   z=35.602+sp*y+cp*h;y=cp*y-sp*h
  }
  const depth=sy*x+cy*y
  return [cy*x-sy*y,ce*depth+se*z,ce*z-se*depth]
 }
 return [0,1,2].map(g=>{
  const origin=point(g,0,0,0)
  const cols=[[1,0,0],[0,1,0],[0,0,1]].map(q=>point(g,...q).map((v,i)=>v-origin[i]))
  return origin.flatMap((v,i)=>[cols[0][i],cols[1][i],cols[2][i],v])
 })
}
function renderMesh(mesh,m,w,h,zoom,focus){
 const pixels=new Uint8ClampedArray(w*h*4),depth=new Float32Array(w*h).fill(Infinity)
 const scale=Math.min(w/415,h/342)*zoom
 const cx=w/2,cz=h/2+scale*focus
 const x=[],y=[],z=[]
 for(let k=0;k<mesh.length;k+=30){
  const r=m[mesh[k+9]]
  for(let i=0;i<3;i++){
   const j=k+i*10,u=mesh[j],v=mesh[j+1],t=mesh[j+2]
   x[i]=cx+scale*(r[0]*u+r[1]*v+r[2]*t+r[3])
   y[i]=cz-scale*(r[8]*u+r[9]*v+r[10]*t+r[11])
   z[i]=r[4]*u+r[5]*v+r[6]*t+r[7]
  }
  const dx=x[1]-x[0],dy=y[1]-y[0],ex=x[2]-x[0],ey=y[2]-y[0],det=dx*ey-dy*ex
  if(det>=-1e-6)continue
  const left=Math.max(0,Math.ceil(Math.min(x[0],x[1],x[2]))),right=Math.min(w-1,Math.floor(Math.max(x[0],x[1],x[2])))
  const top=Math.max(0,Math.ceil(Math.min(y[0],y[1],y[2]))),bottom=Math.min(h-1,Math.floor(Math.max(y[0],y[1],y[2])))
  if(left>right||top>bottom)continue
  const u=mesh[k+3],v=mesh[k+4],t=mesh[k+5]
  const nx=r[0]*u+r[1]*v+r[2]*t,ny=r[4]*u+r[5]*v+r[6]*t,nz=r[8]*u+r[9]*v+r[10]*t
  const light=.51+.58*Math.max(0,-.46*nx-.55*ny+.69*nz)
  const spec=42*Math.pow(Math.max(0,-.25*nx-.88*ny+.4*nz),22)+16*Math.max(0,1+ny)
  const red=mesh[k+6]*255*light+spec,green=mesh[k+7]*255*light+spec,blue=mesh[k+8]*255*light+spec
  for(let j=top;j<=bottom;j++)for(let i=left;i<=right;i++){
   const l=((i-x[0])*ey-(j-y[0])*ex)/det,q=((j-y[0])*dx-(i-x[0])*dy)/det
   if(l<0||q<0||l+q>1)continue
   const d=z[0]+l*(z[1]-z[0])+q*(z[2]-z[0]),index=j*w+i
   if(d>=depth[index])continue
   depth[index]=d
   const off=index*4
   pixels[off]=red;pixels[off+1]=green;pixels[off+2]=blue;pixels[off+3]=255
  }
 }
 return pixels
}
let pitch=0,roll=0,draw=()=>{},cadStatus='Loading assembly'
if(typeof document==='undefined')module.exports={motion,renderMesh}
else{
 const cv=document.querySelector('#grip'),ctx=cv.getContext('2d')
 let yaw=-.8,tilt=-.31,zoom=1,focus=126,old='',pending=false
 const flip=i=>document.querySelector('#flip'+i).checked?-1:1
 fetch('/assembly.bin').then(r=>{if(!r.ok)throw Error();return r.arrayBuffer()}).then(data=>{
  const mesh=new Float32Array(data)
  if(mesh.length!==78074*30)throw Error()
  cadStatus=''
  draw=()=>{
   if(pending)return
   pending=true
   requestAnimationFrame(()=>{
    pending=false
    const w=Math.round(cv.clientWidth*1.45),h=Math.round(cv.clientHeight*1.45)
    const p=pitch*flip(1),r=roll*flip(2)
    const key=[w,h,p,r,yaw,tilt,zoom,focus].join()
    if(!w||!h||key===old)return
    old=key
    if(cv.width!==w||cv.height!==h){cv.width=w;cv.height=h}
    const m=motion(p,r,yaw,tilt)
    let scale=zoom
    if(zoom===1){
     // Fit the projected grip and base even at full roll.
     const reach=Math.abs(m[2][2]*222+m[2][3])+74
     scale=Math.min(1,(w/2-5)/(Math.min(w/415,h/342)*reach))
    }
    ctx.putImageData(new ImageData(renderMesh(mesh,m,w,h,scale,focus),w,h),0,0)
   })
  }
  new ResizeObserver(draw).observe(cv);draw()
 }).catch(()=>cadStatus='Assembly unavailable. Restart the updated server.')
 cv.onpointerdown=e=>cv.setPointerCapture(e.pointerId)
 cv.onpointermove=e=>{
  if(!cv.hasPointerCapture(e.pointerId))return
  yaw+=e.movementX*.012;tilt=Math.max(-1.4,Math.min(1.4,tilt+e.movementY*.01));draw()
 }
 function reset(close){yaw=close?.72:-.8;tilt=-.31;zoom=close?2.05:1;focus=close?42:126;draw()}
 cv.ondblclick=()=>reset(false)
 document.querySelector('#full').onclick=()=>reset(false)
 document.querySelector('#motors').onclick=()=>reset(true)
 for(const i of [1,2]){
  const box=document.querySelector('#flip'+i)
  box.checked=(localStorage.getItem('twinDirection'+i)??(i===1?'1':'0'))==='1'
  box.onchange=()=>{localStorage.setItem('twinDirection'+i,box.checked?'1':'0');draw()}
 }
}
