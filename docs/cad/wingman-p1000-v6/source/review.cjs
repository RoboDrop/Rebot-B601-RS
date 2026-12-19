const {chromium}=require('playwright'), assert=require('node:assert');
(async()=>{const browser=await chromium.launch({channel:'chrome',headless:true,args:['--enable-unsafe-swiftshader']})
try{
 const p=await browser.newPage({viewport:{width:1520,height:1090}}), errors=[];
 p.on('console',m=>{if(m.type()==='error')console.log(m.text())});p.on('pageerror',e=>errors.push(String(e)));
 p.on('request',r=>{if(/^https?:/.test(r.url()))errors.push(r.url())});
 await p.goto('file://'+process.cwd()+'/Explorer.html');
 await p.waitForSelector('body[data-ready=yes]',{timeout:12000});
 console.log(await p.locator('#status').textContent());
 assert.equal(await p.locator('option').count(),80);
 for(const id of ['assembly','explode','drive']){
   await p.locator('#'+id).click();
   assert.equal(await p.locator('#split').inputValue(),id==='explode'?'100':'0');
   await p.locator('main').screenshot({path:id+'.png'});
 }
 await p.locator('#section').click();
 await p.locator('#ram').fill('19');
 assert.match(await p.locator('#limit').innerText(),/P 17.00 mm/);
 await p.locator('main').screenshot({path:'pusher.png'});
 await p.locator('#drive').click();
 await p.locator('#ram').press('End');
 for(const key of ['End','Home']){
  await p.locator('#finger').press(key);
  assert.equal(await p.locator('#ramv').innerText(),'23.50 mm');
  assert.equal(await p.locator('#fingerv').innerText(),key==='End'?'4.5 mm':'0.0 mm')
 }
 await p.locator('#thread').click();
 assert.equal(await p.locator('#part').inputValue(),'Jubilee_body');
 assert.deepEqual(errors,[]);console.log('Independent sliders, part list, presets and local loading OK')
}finally{await browser.close()}})()
