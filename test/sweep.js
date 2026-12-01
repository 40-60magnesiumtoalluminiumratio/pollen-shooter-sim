const S=require('../src/sim.js');
for(const dist of [90,120,150]){console.log('dist',dist);
for(let a=60;a<=80;a+=2.5){let row='';for(let rpm=1500;rpm<=6000;rpm+=150){const p={...S.DEFAULTS,defAngle:a,dist};const b=S.simulate(p,rpm,rpm);row+=b.result==='Scored'?'#':b.result[0]}console.log(String(a).padStart(5),row)}}
const p={...S.DEFAULTS};for(let r=3000;r<=5400;r+=200){const b=S.simulate(p,r,r);console.log(r,b.result,b.after&&b.after.ang.toFixed(0),b.after&&b.after.v.toFixed(2),b.apex.toFixed(2))}
