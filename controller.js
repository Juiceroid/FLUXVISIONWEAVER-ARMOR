// Original objective-routing controller
const F=65536,A=4096;
let m,r,goals,fields,assign;
const dist=(a,b)=>Math.hypot(a.x-b.x,a.y-b.y);
const angle=(x,y)=>Math.round(Math.atan2(y,x)*A/(2*Math.PI))&4095;
const diff=(a,b)=>((b-a+2048)&4095)-2048;
const clamp=(v,l,h)=>Math.max(l,Math.min(h,v));
function tile(x,y){let i=Math.floor(x/F),j=Math.floor(y/F);return i<0||j<0||i>=m.width||j>=m.height?-1:j*m.width+i;}
function open(i){return i>=0&&i<m.terrain.length&&r.terrainSpeed[m.terrain[i]]>0;}
function center(i){return{x:(i%m.width+.5)*F,y:(Math.floor(i/m.width)+.5)*F};}
function neighbors(i){let x=i%m.width;return[x?i-1:-1,x<m.width-1?i+1:-1,i-m.width,i+m.width];}
function field(g){
 let n=m.terrain.length,d=new Int32Array(n);d.fill(-1);
 let start=tile(g.x,g.y);
 if(!open(start)){let best=Infinity;for(let i=0;i<n;i++)if(open(i)){let v=dist(g,center(i));if(v<best){start=i;best=v;}}}
 let q=new Int32Array(n),h=0,t=0;
 if(start>=0){q[t++]=start;d[start]=0;}
 while(h<t){let i=q[h++];for(let j of neighbors(i))if(open(j)&&d[j]===-1){d[j]=d[i]+1;q[t++]=j;}}
 return d;
}
function clear(a,b){let n=Math.max(1,Math.ceil(dist(a,b)/(F*.35)));for(let k=1;k<=n;k++)if(!open(tile(a.x+(b.x-a.x)*k/n,a.y+(b.y-a.y)*k/n)))return false;return true;}
function waypoint(u,j){
 let i=tile(u.x,u.y),d=fields[j],g=goals[j];
 if(dist(u,g)<F*6&&clear(u,g))return g;
 if(i<0||d[i]<0)return g;
 let best=i;
 for(let k=0;k<4;k++){let next=best;for(let q of neighbors(best))if(open(q)&&d[q]>=0&&d[q]<d[next])next=q;if(next===best||!clear(u,center(next)))break;best=next;}
 return center(best);
}
function move(o,u,g,s){let e=diff(u.heading,angle(g.x-u.x,g.y-u.y));o.steer=Math.round(clamp(e/s.turnRate,-1,1)*F);o.throttle=Math.abs(e)>350||dist(u,g)<F*.45?0:F;if(u.blocked){o.throttle=-Math.round(F*.4);o.steer=F;}}
function lane(u,c,units){let dx=c.x-u.x,dy=c.y-u.y,den=dx*dx+dy*dy;for(let a of units){if(!a.alive||a.id===u.id||a.kind==='drone')continue;let t=((a.x-u.x)*dx+(a.y-u.y)*dy)/den;if(t>0&&t<1&&Math.hypot(a.x-u.x-t*dx,a.y-u.y-t*dy)<F*1.4)return false;}return true;}

globalThis.controller={
 draft(h){let pick=['mbt','apc','apc','scout'];return h.draft&&pick.every(k=>h.draft.roster.includes(k))&&pick.reduce((a,k)=>a+h.draft.costs[k],0)<=h.draft.budget?pick:undefined;},
 hello(h){
 m=h.map;r=h.rules;goals=h.objectives?.length?h.objectives:[{x:m.width*F/2,y:m.height*F/2,radius:3*F,weight:1}];fields=goals.map(field);assign={};
 let load=goals.map(()=>0),us=h.units.slice().sort((a,b)=>Number(b.kind==='apc')-Number(a.kind==='apc'));
 for(let u of us){let best=0,s=-Infinity;for(let j=0;j<goals.length;j++){let dd=fields[j][tile(u.x,u.y)],z=(goals[j].weight||1)/(12+Math.max(0,dd))/(1+load[j]*.85);if(z>s){s=z;best=j;}}assign[u.id]=best;load[best]++;}
 },
 tick(o){
 let units=[];
 for(let u of o.units){if(!u.alive)continue;
 let s=r.units[u.kind],gun=s.gun,order={id:u.id},j=assign[u.id]??0,g=goals[j];
 let c=null,bs=-Infinity;
 for(let x of o.contacts){if(x.kind==='drone'&&!gun.antiAir)continue;let d=dist(u,x),z=(x.kind==='mbt'?1.25:1)*(1.4-(x.hpFrac??F)/F*.4)/(1+d/F);if(z>bs){bs=z;c=x;}}
 let near=c&&dist(u,c)<=gun.maxRange*.93,hold=dist(u,g)<Math.max(F,g.radius*.75);
 if(o.canMove&&!hold&&(!near||u.kind==='apc'||u.kind==='scout'))move(order,u,waypoint(u,j),s);
 if(c&&gun.mode==='direct'){
 let d=dist(u,c),t=d/Math.max(1,gun.shellSpeed),a=c.heading/A*Math.PI*2;
 let lead={x:Math.round(c.x+Math.cos(a)*c.speed*t*.75),y:Math.round(c.y+Math.sin(a)*c.speed*t*.75)};
 order.aimAt=[lead.x,lead.y];
 if(u.reload===0&&u.ammo!==0&&d<=gun.maxRange*.95&&lane(u,lead,o.units)&&Math.abs(diff(u.turret,angle(lead.x-u.x,lead.y-u.y)))<=gun.aimTolerance){order.fire=true;order.throttle=0;order.steer=0;}
 }
 units.push(order);
 }
 return{units};
 }
};
