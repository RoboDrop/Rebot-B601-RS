"""Build a self-contained, read-only purchasing reference with editable local estimates."""
import csv
import json
import re
from pathlib import Path
from html import escape as h

root=Path(__file__).resolve().parents[1]
def read(name):
    with (root/name).open(newline='') as f:
        return list(csv.DictReader(f))
rows=read('Quote.csv')
orders=['DigiKey','Bolt Depot']
destinations=['DigiKey','Pololu','Bolt Depot','Home Depot']
delivery=read('Delivered.csv')
freight={r['Supplier']:r for r in delivery if r['Scenario']=='All listed supplies missing'}
petg=freight['DigiKey']['Freight allowance USD']
freight.update({r['Supplier']:r for r in delivery if r['Scenario']=='Core'})
def total(scenario):
    return next(r['Estimated delivered USD'] for r in delivery if r['Scenario']==scenario and r['Supplier']=='Estimated remaining')
with (root/'BOM.csv').open(newline='') as f:
    PAID=sum(float(r['Extended']) for r in csv.DictReader(f) if r['Group']=='Paid')
core=[r for r in rows if r['Class']=='Proposed']
import_lines=[r for r in core if r['Checkout']=='DigiKey']
def money(n):
    return '$'+format(float(n),'.2f')
def sum_lines(items):
    return money(sum(float(r['USD merchandise']) for r in items))
def items_table(items,extra=False):
    out=['<div class="lines '+('extra' if extra else 'main')+'"><div class="row legend"><span>Qty</span><span>Part number · direct link</span><span>Use</span><span>Each</span><span>Line</span></div>']
    for r in items:
        seller,ref,price,qty=r['Seller'],r['Reference'],r['USD merchandise'],r['Purchase quantity']
        note=r['Notes'].replace('Stock check. ','').replace('Order individual pieces','')
        code=r['DigiKey order code']
        sub=seller if extra else ('Pololu · ' if seller=='Pololu' else '')+code
        unit=r['Unit USD']
        per=money(unit) if float(unit)>=.10 else '$'+unit.rstrip('0')
        box=(f'<input type=checkbox aria-label="Add {h(ref)}" data-shop="{h(seller)}" data-cents="{round(float(price)*100)}" '+('id=petg' if 'PETG' in ref else '')+'>' if extra else '')
        out.append(f"""<div class="row product" data-seller="{h(seller)}">
        <span class="qty">{box}{qty}</span>
        <div><a class="part" rel="noreferrer" target="_blank" href="{h(r['Supplier URL'])}">{h(ref)}</a><small>{h(sub)}</small></div>
        <div class="purpose">{h(r['Purpose'])}<small>{h(note)}</small></div>
        <span class="each">{per}</span><strong>{money(price)}</strong></div>""")
    return ''.join(out)+'</div>'
doc="""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Wingman R5 · Two orders</title>
<style>
*{box-sizing:border-box}html{color-scheme:light;scroll-padding:12px}body{margin:0;background:#f1f4f5;color:#182e3b;font:15px/1.48 -apple-system,BlinkMacSystemFont,system-ui,sans-serif;font-variant-numeric:tabular-nums}
main{max-width:1130px;margin:auto;padding:30px 26px 70px}a{color:#00695f;text-decoration-color:#8ab5b1;text-underline-offset:3px}a:hover{color:#ac490f;text-decoration-color:currentColor}header{background:#123348;color:white;padding:25px 30px;border-radius:17px}header p{color:#cedee8;margin:0}header a{color:white}h1{margin:4px 0 13px;letter-spacing:-1.4px;font-size:clamp(27px,4vw,39px);line-height:1.17}h2{margin:0;letter-spacing:-.45px;font-size:23px}p{margin:.5em 0}.eyebrow{font-size:12px;font-weight:700;color:#91e5cc;letter-spacing:1.8px;text-transform:uppercase}
.metrics{display:flex;flex-wrap:wrap;gap:10px 48px;border-top:1px solid #466173;padding-top:15px;margin-top:18px}.metrics span{font-size:13px;color:#cddce6}.metrics b{display:block;color:white;font-size:26px;letter-spacing:-.6px}.metrics span:first-child b{color:#98f4d2}
nav{display:flex;flex-wrap:wrap;gap:8px 18px;margin:16px 1px;font-size:14px;font-weight:600}nav a{white-space:nowrap}
section{margin-top:19px;padding:22px 25px;background:white;border:1px solid #dce4e7;border-radius:15px}aside{margin:15px 0 0;border-left:4px solid #c07d37;padding:12px 18px;background:#fff7e8;color:#643a13;font-size:14px}aside a{color:inherit}
small,.note{display:block;color:#506573;font-size:13px}small:empty{display:none}small{margin-top:3px}b{font-weight:650}
.bar{display:flex;gap:8px;align-items:center;justify-content:space-between;flex-wrap:wrap}.bar b{font-size:17px}button,.download{display:inline-block;background:#03695e;color:white;text-decoration:none;cursor:pointer;font:600 14px system-ui;padding:8px 12px;border:0;border-radius:7px}button:hover,.download:hover{background:#194b56;color:white}.lite{color:#165a55;background:#e9f3f1}input{font:inherit;color:inherit;accent-color:#007364}input[type=number]{max-width:85px;padding:5px;background:#f7fafc;border:1px solid #cbd9df;border-radius:5px;text-align:right;appearance:textfield}input::-webkit-inner-spin-button{appearance:none}input[type=checkbox]{width:18px;height:18px;margin:0 6px 0 0;vertical-align:middle}
table{width:100%;border-collapse:collapse;margin:8px 0 0}th,td{text-align:right;padding:8px 5px;border-bottom:1px solid #e5ecef}th{font-size:13px;font-weight:600;color:#526875}th:first-child,td:first-child{text-align:left;padding-left:0}tfoot{font-weight:700}tfoot td{border:0}td:last-child{font-weight:650}.scroll{overflow:auto}
.lines{margin-top:12px}.row{display:grid;grid-template-columns:48px minmax(155px,1fr) minmax(200px,1.65fr) 67px 70px;align-items:start;gap:10px;padding:11px 0;border-bottom:1px solid #e3eaed}.row:last-child{border:0;padding-bottom:1px}.row>:nth-child(n+4){text-align:right}.row>div{overflow-wrap:anywhere}.row>a,.part{font-weight:650}.legend{color:#506573;font-size:13px;font-weight:600;background:#f3f7f8;padding:7px 0}.qty,.legend>:first-child{text-align:center;font-weight:650}.extra .row:has(:checked){background:#eefaf6}.purpose{font-size:14px}.tag{font-size:12px;color:#0e766a;font-weight:750;letter-spacing:1px}.note a{font-weight:600}.cta{display:flex;gap:9px;flex-wrap:wrap;margin:10px 0}footer{margin-top:18px}#stock p{max-width:870px}
@media(max-width:720px){main{padding:12px 10px 45px}section,header{padding:16px}.metrics{gap:10px 23px}.metrics b{font-size:21px}.metrics span{font-size:12px}.row{grid-template-columns:46px minmax(0,1fr) 64px;gap:3px 7px}.purpose{grid-column:2/-1}.row>strong{grid-column:3;grid-row:1}.row .each,.legend{display:none}.part{font-size:14px}.extra .qty{font-size:13px}table{min-width:610px;font-size:14px}h2{font-size:21px}small{font-size:12px}aside{padding:10px;font-size:13px}}
@media print{body{font-size:10pt;background:white}main{padding:0}header{background:white;padding:0}header,header p,.metrics b,.metrics span,.metrics span:first-child b,.eyebrow{color:#123348}nav,button,.download{display:none}section{padding:10px 0;border:0;margin-top:10px}input[type=number]{border:0;background:white}h2,.bar,.legend{break-after:avoid}.row{break-inside:avoid;gap:6px;padding:6px 0}.purpose,small{font-size:9pt}.scroll{overflow:visible}a{text-decoration:none}.row{grid-template-columns:36px 1fr 1.4fr 49px 55px}table{min-width:0}}
</style></head>
<body><main><header><div class=eyebrow>Wingman · V6 R5 &nbsp; / &nbsp; One prototype</div>
<h1>Electric pipette holder</h1>
<p>Both motors are bought. __LINES__ line items remain across two checkouts. Pololu ships separately through DigiKey.</p>
<div class=metrics aria-live=polite><span>Estimated remaining<b id=remaining></b></span><span>With paid orders<b id=total></b></span><span>Merchandise<b id=goods></b></span><span>Already paid<b>__PAID__</b></span></div>
</header>
<nav><a href=#electronics>1 &nbsp;DigiKey</a><a href=#hardware>2 &nbsp;Bolt Depot</a><a href=#stock>Workshop supplies</a><a href="DigiKey-R5.csv" download>DigiKey CSV ↓</a><a href="Quote.csv" download>Full list ↓</a></nav>
<aside><b>M8 fit depends on the modules.</b> This list fits a female robot socket (WM1-A-01-01-01) and a male tool socket (WM1-A-01-02-01). For a <b>female WM1-A-01-02-02a</b> only, replace the CDM818 line with one <a href="https://www.digikey.com/en/products/detail/same-sky-formerly-cui-devices/CDM817-08A-01MRA-1M-67/16682039">CDM817 male, 1 m ($14.98)</a> instead. That variant totals __VARIANT__ remaining. The import and worksheet use the standard pair. Both leads are M8 A-coded, 8-pin, right-angle. The 1.5 m wrist route, 51 mm moving bend radius and elbow orientation remain unverified. <a href="https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_Brochure.pdf#page=21">Module drawings</a></aside>
<section id=costs><div class=bar><h2>Delivered cost estimate</h2><button class=lite id=reset>Reset estimates</button></div>
<p class=note>USD per shipment. Edit allowances or the tax rate locally. Changes last until reload. No supplier connection.</p>
<div class=scroll><table><thead><tr><th>Checkout / shipper</th><th>Goods</th><th>Shipping</th><th>Duty</th><th>Tax</th><th>Delivered</th></tr></thead><tbody>"""
for i,name in enumerate(destinations):
    r=freight[name]
    label=['1 · DigiKey','1 · Pololu via DigiKey','2 · Bolt Depot','3 · Home Depot pickup'][i]
    doc+=f'<tr id="r{i}"><td>{label}</td><td id=g{i}></td>'
    for code,key,title in [('f','Freight allowance USD','Shipping'),('d','Duty reserve USD','Duty')]:
        doc+=f'<td><input aria-label="{title} for {name}" type=number step=.01 min=0 id={code}{i} value="{r[key]}"></td>'
    doc+=f'<td id=t{i}></td><td id=v{i}></td></tr>'
doc+="""</tbody><tfoot><tr><td>Remaining</td><td id=sg></td><td id=sf></td><td id=sd></td><td id=st></td><td id=sv></td></tr></tfoot></table></div>
<div class=bar><label>Tax rate &nbsp;<input id=rate type=number value=10.25 min=0 step=.01> %</label><a href="COST.md">Assumptions and alternatives</a></div>
<p class=note>Tax applies to goods and duty in this estimate. If freight includes import charges, enter zero duty for that shipment. Workshop stock is assumed below. Actual charges are unknown until checkout.</p></section>"""
for i,name in enumerate(orders):
    items=[r for r in rows if r['Checkout']==name and r['Class']=='Proposed']
    anchor=['electronics','hardware'][i]
    note=['One import includes __DIRECT__ direct lines and three fulfilled by Pololu. Add optional supplies separately. No items from the paid orders are repeated.',
          'Order individual pieces. Use the last two set screws as loose side pins, socket out, without torque. The cover traps them. Their wear in plastic is untested.'][i]
    doc+=f'<section id={anchor}><div class=tag>ORDER {i+1} &nbsp; / &nbsp; {len(items)} LINES</div><div class=bar><h2>{name}</h2><b>{sum_lines(items)} goods</b></div><p>{note}</p>'
    if i==0:
        doc+='''<div class=cta><a class=download download href="DigiKey-R5.csv">DigiKey import · __IMPORT__ lines ↓</a><a class="download lite" href="Wiring.svg">Wiring diagram</a></div>
<p class=note>Use the flex-rated Phoenix male on the wrist and the Same Sky female on the tool. Together they cost $41.08. Two 3 × 1 mm discs fill each magnet pocket. Cut PAD2 to 100 × 60 mm.</p>'''
    if i==1:
        doc+='<a href="ASSEMBLY.md#parts-used-in-the-model">Pin fit and assembly</a>'
    doc+=items_table(items)+'</section>'
stock=[r for r in rows if r['Class']=='Stock check']
doc+='''<section id=stock><div class=bar><h2>Supplies only if missing</h2><b id=extra></b></div>
<p>Tick missing items to include them above. Epoxy and solder use a local pickup. Selecting PETG raises estimated DigiKey freight to $8.49. Hand tools, taps, soldering tools and a multimeter are assumed available.</p>
<div class=cta><button class=lite id=all>Add all seven</button><button class=lite id=none>Clear supplies</button><a class=download href=#costs>Review updated total ↑</a></div>'''
doc+=items_table(stock,True)
doc+='''<p class=note>All seven add __STOCK__ before shipping and tax. Default estimate if all seven are missing is __ALL__ remaining and __ALLPAID__ including the paid orders.</p></section>
<footer class=note>The donor, fitted Jubilee receiver, Wingman set, two interface modules and printer are on hand. The original 11 DigiKey lines were paid once. The paid total uses the eBay listing prices for the two motors, not receipts. Prototype fit, force and loaded docking are unverified.
<nav><a href="BOM.csv">Full ledger</a><a href="Delivered.csv">Delivery estimates</a><a href="Quote.md">Text list</a><a href="Explorer.html">3D assembly</a><a href="ELECTRICAL.md">Pinouts</a></nav></footer>
</main><script>'''
doc+='const suppliers='+json.dumps(destinations)+',base='+json.dumps([round(float(freight[n]['Goods USD'])*100) if n!='Home Depot' else 0 for n in destinations])+',heavy='+json.dumps(petg)+';'
doc+="""
const el=id=>document.getElementById(id), extras=Array.from(document.querySelectorAll('input[type=checkbox]'));
const fmt=c=>'$'+(c/100).toFixed(2), cents=id=>Math.max(0,Math.round(100*Number(el(id).value||0)));
function recompute(){
 const values=base.slice(), totals=[0,0,0,0,0];let added=0;
 for(const x of extras)if(x.checked){let c=Number(x.dataset.cents);values[suppliers.indexOf(x.dataset.shop)]+=c;added+=c}
 values.forEach((g,i)=>{
  el('r'+i).hidden=!g;
  if(!g)return;
  let f=cents('f'+i),d=cents('d'+i),t=Math.round((g+d)*cents('rate')/10000),v=g+f+d+t;
  [g,f,d,t,v].forEach((c,j)=>{totals[j]+=c;if(j!==1&&j!==2)el('g f d t v'.split(' ')[j]+i).textContent=fmt(c)});
 });
 totals.forEach((v,i)=>el('s'+'gfdtv'[i]).textContent=fmt(v));
 for(const [id,n] of Object.entries({remaining:totals[4],total:totals[4]+__PAIDCENTS__,goods:totals[0]}))el(id).textContent=fmt(n);
 el('extra').textContent=fmt(added)+' selected';
}
function changeFreight(){let f=el('f0');if([Number(heavy),Number(f.defaultValue)].includes(Number(f.value)))f.value=el('petg').checked?heavy:f.defaultValue}
document.addEventListener('input',e=>{if(e.target.id==='petg')changeFreight();recompute()});
for(const k of ['all','none','reset'])el(k).onclick=()=>{
 if(k==='reset')document.querySelectorAll('input[type=number]').forEach(f=>f.value=f.defaultValue);
 extras.forEach(x=>x.checked=k==='all');changeFreight();recompute()
};
recompute();
</script></body></html>"""
for key,value in {'LINES':len(core),'IMPORT':len(import_lines),'DIRECT':sum(r['Seller']=='DigiKey' for r in import_lines),
    'PAID':money(PAID),'PAIDCENTS':round(PAID*100),'VARIANT':money(total('Core with a male tool lead')),
    'STOCK':sum_lines(r for r in rows if r['Class']=='Stock check'),'ALL':money(total('All listed supplies missing')),
    'ALLPAID':money(float(total('All listed supplies missing'))+PAID)}.items():
    doc=doc.replace(f'__{key}__',str(value))
assert not re.search(r'__[A-Z]+__',doc)
(root/'Quote.html').write_text(doc)
