"""Generate review BOM. Unknown prices are blank. Nothing is ordered."""
import csv,decimal
from pathlib import Path
root=Path(__file__).resolve().parents[1]
D=decimal.Decimal
rows=[]
def line(group,ref,name,need,qty='',price='',url='',note='',currency='USD',pack=''):
    ext='' if price=='' else str((D(str(qty))*D(str(price))).quantize(D('.01')))
    rows.append([group,ref,name,need,pack,qty,price,ext,currency,url,note])
def paid(ref,name,q,price,code):
    line('Paid',ref,name,q,q,price,('https://www.digikey.com/en/products/result?keywords=MFR-25FRF52-4K7' if ref.endswith('4K7') else 'https://www.digikey.com/en/products/detail/'+code),'Receipt quantity. No reorder.')
paid('SC1631','Pico 2',1,6.12,'raspberry-pi/SC1631/24627142')
paid('MAX3485CPA+','PDIP8 RS485',1,11.14,'analog-devices-inc-maxim-integrated/MAX3485CPA/1702227')
paid('US5881LUA-AAA-000-BU','Unipolar Hall UA',2,.67,'melexis-technologies-nv/US5881LUA-AAA-000-BU/431876')
paid('0251001.MXL','1 A axial fuse',1,1.24,'littelfuse-inc/0251001-MXL/700718')
paid('EEU-FC1V101','100 uF 35 V',2,.6,'panasonic-industry/EEU-FC1V101/266303')
paid('1N5819RLG','Schottky',1,.56,'onsemi/1N5819RLG/917656')
paid('K104K15X7RF5TH5','100 nF 50 V (8 allocated)',10,.17,'vishay-beyschlag-draloric-bc-components/K104K15X7RF5TH5/286555')
paid('MFR-25FBF52-10K','10k 1/4 W',10,.042,'yageo/MFR-25FBF52-10K/13219')
paid('MFR-25FBF52-1K','1k 1/4 W',4,.10,'yageo/MFR-25FBF52-1K/13011')
paid('MFR-25FBF52-120R','120 ohm (one optional spare)',2,.10,'yageo/MFR-25FBF52-120R/9138050')
paid('MFR-25FRF52-4K7','4k7 1/4 W as invoiced',2,.10,'yageo/MFR-25FRF52-4K7/13195')
ebay='Listing price, not the receipt. Replace with the amount charged.'
line('Paid','NC35-120','P motor, 35 mm non-captive with 120 mm screw. Shipping and import fees included',1,1,25.50,'https://www.ebay.com/itm/327118434514',ebay)
line('Paid','25443-12-905','E motor, Haydon Kerk captive, used, lot of 4',1,1,29.99,'https://www.ebay.com/itm/287382605909',ebay+' One is used. Three are spares.',pack='Lot of 4')
line('Paid','25443-12-905 shipping','E motor lot shipping',1,1,7.70,'https://www.ebay.com/itm/287382605909',ebay)
for n,p in [('Freight',13.99),('Tax',2.65),('Estimated tariff billed',1.37)]:line('Paid','DigiKey',n,1,1,p)
for part,n,q in [('7010101014','ONiLAB lower stack and retained ejector',1),('Jubilee c1dcc98','Existing fitted receiver',1),('WM1-P set','Wingman robot, tool side, holder',1),('Labels pending','Wingman electrical modules',2),('MK3S','Printer and 0.4 mm nozzle',1)]:
    line('Owned',part,n,q,0,0,note='Incremental cost only')
def offer(vendor,part,name,q,p,url,note=''):
    line(vendor,part,name,q,q,p,url,note,pack=1)
offer('Distribution','A04ZR04ZR28H305B','JST 4-pin 1.5 mm cable, 305 mm, for the E motor connector',1,1.96,'https://www.digikey.com/en/products/detail/jst-sales-america-inc/A04ZR04ZR28H305B/6009418','Cut one end off. Price taken from the sister part A04ZR04ZR28H305A. Check price and stock. Skip if the eBay lot includes leads.')
offer('Distribution','EEU-FC1H470','47 uF 50 V buck input',1,.49,'https://www.digikey.com/en/products/detail/panasonic-industry/EEU-FC1H470/266330')
offer('Pololu','1182','A4988 driver with header strips',2,9.19,'https://www.digikey.com/en/products/detail/pololu/1182/10450403')
offer('Pololu','2843','D24V5F5 5 V regulator with header',1,8.95,'https://www.digikey.com/en/products/detail/pololu/2843/10451170')
offer('Pololu','965','Pico header 1x40 split into 2x20',1,.95,'https://www.digikey.com/en/products/detail/pololu/965/26906582')
def bolt(code,name,q,price):
    offer('Bolt Depot',str(code),name,q,price,'https://boltdepot.com/Product-Details?product='+str(code),'Order individual pieces')
bolt(22520,'M6x16 cap, tool side',4,.44)
bolt(22484,'M4x12 cap, mount to deck',2,.17)
bolt(22624,'M3x12 90-degree flat head, body ears',2,.18)
bolt(22982,'M4 hex nut, adapter',2,.06)
bolt(22820,'M3x12 button, two P flange and two E flange',4,.15)
bolt(22981,'M3 hex nut, two P flange, two E flange, four cover, four feet, two ears, one E output',15,.05)
bolt(22993,'M3 DIN 985, P cross clamp only',1,.10)
offer('Distribution','1404182','Phoenix Contact male, M8 A, 8-pin right angle, 1.5 m PUR',1,24.51,'https://www.digikey.com/en/products/detail/phoenix-contact/1404182/4080333','Moving wrist. Standard female robot module.')
offer('Distribution','CDM818-08A-01FRA-1M-67','Same Sky female, M8 A, 8-pin right angle, 1 m PVC',1,16.57,'https://www.digikey.com/en/products/detail/same-sky-formerly-cui-devices/CDM818-08A-01FRA-1M-67/16682042','Fixed on removable tool. Requires male tool module.')
offer('Distribution','WSU120-1000','Triad 12 V 1 A US supply, 5.5 x 2.1 mm center positive',1,8.00,'https://www.digikey.com/en/products/detail/triad-magnetics/WSU120-1000/3094981','Standard positive center only. Paid axial fuse goes in the positive lead.')
bolt(4527,'M6 zinc washer 6.4 ID, 12 OD, 1.4 to 1.8 thick',4,.05)
bolt(18940,'M3x14 button, 4 feet and 4 cover',8,.15)
bolt(6383,'M3x20 cap, P split clamp',1,.07)
bolt(7689,'M2.5x5 pan, board fasteners',4,.05)
bolt(8702,'M2.5 × 8 cup-point set screw, as captive side pin',2,.36)
rows[-1][-1]='Slip in by hand with socket out. No tapping or preload. See assembly note.'
def dk(part,name,q,price,path,note=''):
    offer('DigiKey',part,name,q,price,'https://www.digikey.com/en/products/detail/'+path,note)
dk('Adafruit 368','2.1 mm female DC jack to screw terminals',1,2.00,'adafruit-industries-llc/368/1528-1386-ND/5629434','Fixed end only, secure and insulate terminals')
dk('Adafruit 6181','24 AWG silicone ribbon, 10 cores × 1 m',1,2.95,'adafruit-industries-llc/6181/26690434','Split for short power leads, Hall wiring and jumpers. Mark both ends.')
dk('109-UV100M-001','100 mm UV nylon cable ties',10,.032,'cnc-tech/109-UV100M-001/24420780','8 installed. The 10-piece price break costs less than 8 singles.')
rows[-1][3]=8
dk('8015','Radial Magnets N35 discs, 3 × 1 mm axial',4,.29,'radial-magnets-inc/8015/15276818','Two face-to-face pairs. One 3 × 2 mm stack per axis.')
dk('PAD2','BusBoard PadBoard-2, 100 × 80 mm plated, 39 × 31',1,14.02,'busboard-prototype-systems/PAD2/19200351','Trim to 100 × 60, retaining central 23 rows.')
dk('FIT0737','DFRobot USB-A to RS485, CH340',1,8.50,'dfrobot/FIT0737/13688358','Use A+, B− and GND. Leave 5 V disconnected.')
stockmark='Stock check. '
def supply(code,name,price,path,note):
    dk(code,name,1,price,path,stockmark+note)
supply('Adafruit 4559','Multicolor heat shrink, 280 pieces',9.95,'adafruit-industries-llc/4559/12396896','Insulation, fuse sleeves and wire ID. No marker needed.')
supply('CQT2-10MM','Chip Quik polyimide tape, 10 mm × 33 m',4.90,'chip-quik-inc/CQT2-10MM/27526855','Board insulation, magnet retention and edge protection.')
supply('Adafruit 592','USB-A to Micro-B data cable, 3 ft',2.95,'adafruit-industries-llc/592/10669955','Pico programming, only if missing.')
supply('Adafruit 5030','USB-C plug to USB-A socket adapter',.95,'adafruit-industries-llc/5030/14617347','Only for a USB-C host without an available USB-A port or hub.')
supply('HYPER-PETG TRANSPARENT 1KG','Creality Hyper PETG, 1.75 mm, 1 kg',23.69,'creality-3d/HYPER-PETG-TRANSPARENT-1KG/25021665','Only if short of PETG. Allow about 0.4 kg plus contingency.')
offer('Home Depot','1943587','Loctite Quick Set epoxy, 0.85 oz syringe',1,8.98,'https://www.homedepot.com/p/205761597',stockmark+'Bond magnet stacks and sensors. Check polymer compatibility.')
offer('Home Depot','327788','Bernzomatic electronics rosin-core solder, 0.5 oz',1,9.88,'https://www.homedepot.com/p/100494065',stockmark+'Use electronics solder and a soldering iron. No plumbing flux.')
vendors=['DigiKey','Pololu','Bolt Depot','Home Depot']
checkout={'DigiKey':'DigiKey','Pololu':'DigiKey','Bolt Depot':'Bolt Depot','Home Depot':'Home Depot'}
for r in rows:
    if r[0]=='Distribution':r[0]='DigiKey'
purchase=sorted((r for r in rows if r[0] in vendors),key=lambda r:(r[-1].startswith(stockmark),vendors.index(r[0])))
rows=[r for r in rows if r[0] not in vendors]+purchase
line('Reuse','CDM818 tail','RS485 breakout and common', '0.25 m',0,0,note='Cut from the 1 m fixed tool lead only after allowing for the actual run and slack. No second cable.')
line('Reuse','6181','Power pigtails and signal jumpers','As routed',0,0,note='Split the single purchased ribbon.')
dkrefs={'1182':'2183-1182-ND','2843':'2183-2843-ND','965':'2183-965-ND','A04ZR04ZR28H305B':'455-3042-ND','EEU-FC1H470':'P10321-ND','1404182':'277-17002-ND','CDM818-08A-01FRA-1M-67':'2223-CDM818-08A-01FRA-1M-67-ND','WSU120-1000':'237-1455-ND','Adafruit 368':'1528-1386-ND','Adafruit 6181':'1528-6181-ND','109-UV100M-001':'1175-109-UV100M-001-ND','8015':'469-8015-ND','PAD2':'4526-PAD2-ND','FIT0737':'1738-FIT0737-ND'}
def money(v):return D(str(v)).quantize(D('.01'),rounding=decimal.ROUND_HALF_UP)
def subtotal(seq):return sum((D(r[7]) for r in seq),D(0))
core=[r for r in purchase if not r[-1].startswith(stockmark)]
stock=[r for r in purchase if r[-1].startswith(stockmark)]
assert {r[1] for r in core if checkout[r[0]]=='DigiKey'}==set(dkrefs)
with (root/'DigiKey-R5.csv').open('w',newline='') as f:
    w=csv.writer(f);w.writerow(['DigiKey Part Number','Quantity'])
    for r in core:
        if checkout[r[0]]=='DigiKey':w.writerow([dkrefs[r[1]],r[5]])
with (root/'Quote.csv').open('w',newline='') as f:
    w=csv.writer(f);w.writerow(['Class','Checkout','Seller','Reference','Purchase quantity','Pack or piece','Purpose','USD merchandise','Supplier URL','Notes','Unit USD','DigiKey order code'])
    for r in purchase:w.writerow(['Stock check' if r in stock else 'Proposed',checkout[r[0]],r[0],r[1],r[5],r[4],r[2],r[7],r[9],r[10],r[6],dkrefs.get(r[1],'')])
# Budget allowances, not checkout prices. Use actual tax / freight / duty when known.
PAID=subtotal(r for r in rows if r[0]=='Paid')
rates={'Pololu':(6.5,0),'DigiKey':(4.99,4.50),'Bolt Depot':(9,0),'Home Depot':(0,0)}
tax=D('0.1025')
def estimate(items,wide=False):
    table=[]
    for seller in vendors:
        goods=subtotal(r for r in items if r[0]==seller)
        if not goods:continue
        ship,duty=map(money,rates[seller])
        if wide and seller=='DigiKey':ship=money(8.49)
        sales=money((goods+duty)*tax)
        table.append((seller,goods,ship,duty,sales,goods+ship+duty+sales))
    return table
def full(t):return [sum(col) for col in list(zip(*t))[1:]]
def cash(v):return f'${v:.2f}'
for name,items,wide in [('Main',core,False),('All supplies missing',purchase,True)]:print(name,estimate(items,wide),full(estimate(items,wide)))
with (root/'Delivered.csv').open('w',newline='') as f:
    w=csv.writer(f);w.writerow(['Scenario','Supplier','Goods USD','Freight allowance USD','Duty reserve USD','Tax estimate USD','Estimated delivered USD'])
    for title,items,wide in [('Core',core,False),('All listed supplies missing',purchase,True)]:
        table=estimate(items,wide)
        for r in table:w.writerow([title,*r])
        w.writerow([title,'Estimated remaining',*full(table)])
        w.writerow([title,'Including paid orders','','','','',full(table)[-1]+PAID])
    swapped=[r[:7]+['14.98']+r[8:] if r[1]=='CDM818-08A-01FRA-1M-67' else r for r in core]
    variant=full(estimate(swapped))[-1]
    w.writerow(['Core with a male tool lead','Estimated remaining',*full(estimate(swapped))])
for seller,goods,ship,duty,sales,total in estimate(core):
    for key,n in [('Economy shipping including minimum fees',ship),('Import and brokerage allowance',duty),('Tax or use tax estimate',sales)]:
        line('Estimated charges',seller,key,1,1,n,note='Core budget estimate only. Replace with actual charges, including any duty collected at checkout.')
with (root/'BOM.csv').open('w',newline='') as f:
    w=csv.writer(f);w.writerow(['Group','Supplier code or spec','Description','Required','Minimum pack if known','Pricing qty','Unit or pack price','Extended','Currency','Reference URL','Condition']);w.writerows(rows)
assert PAID==D('42.53')+D('63.19')
with (root/'Quote.md').open('w') as f:
    def emit(s=''):print(s,file=f)
    emit('# R5 · Two checkouts for one prototype')
    emit()
    digikey=[r for r in core if checkout[r[0]]=='DigiKey']
    emit(f'[Interactive checklist](Quote.html) · [DigiKey import, {len(digikey)} lines](DigiKey-R5.csv) · [Cost assumptions](COST.md) · [Full ledger](BOM.csv)')
    coretotal=full(estimate(core))[-1]
    emit(f'\nEstimated {cash(coretotal)} remaining and {cash(coretotal+PAID)} including the DigiKey order and both eBay motors already bought. The eBay amounts are listing prices. Excludes items listed separately under supplies. Assumes a female robot module and a male tool module, US outlet, 10.25% sales tax and the existing Jubilee print. Only the original receiver has been fitted. Check the [module variants and cable lengths](ELECTRICAL.md#fixed-end-and-removable-plug) before ordering. Both DigiKey rows go in one checkout. Pololu fulfills its own parcel. Freight, duty and tax are estimates.\n')
    labels=['1 · DigiKey','1 · DigiKey Marketplace (Pololu)','2 · Bolt Depot','Supplies only if missing']
    emit('The DigiKey import covers $'+str(subtotal(r for r in core if checkout[r[0]]=='DigiKey'))+' in merchandise. Use one copy of the import. Do not repeat the three Pololu lines. The heat shrink, tape, solder, epoxy, PETG and USB items below are separate.\n')
    emit('If the tool is the **female WM1-A-01-02-02a**, replace the one female CDM818 line with **1 × [CDM817-08A-01MRA-1M-67](https://www.digikey.com/en/products/detail/same-sky-formerly-cui-devices/CDM817-08A-01MRA-1M-67/16682039)**, DigiKey 2223-CDM817-08A-01MRA-1M-67-ND, $14.98. Keep the wrist lead. That variant is '+cash(variant)+' estimated remaining under the same assumptions.\n')
    emit('|Shipment|Merchandise|Shipping|Duty reserve|Tax|Estimated delivered|\n|---|---:|---:|---:|---:|---:|')
    for label,*nums in estimate(core)+[('**Remaining**',*full(estimate(core)))]:emit('|'+(labels[vendors.index(label)] if label in vendors else label)+'|'+'|'.join(map(cash,nums))+'|')
    for i,k in enumerate(vendors[:3]+['Supplies only if missing'],1):
        lines=stock if i==4 else [v for v in core if v[0]==k]
        emit('\n## '+labels[i-1]+' · '+cash(subtotal(lines))+'\n')
        emit('|Qty|Direct part link|Description|Each|Line|Notes|\n|---:|---|---|---:|---:|---|')
        for r in lines:
            ref=r[1] if i!=4 else r[0]+' '+r[1]
            unit=cash(D(str(r[6]))) if money(r[6])==D(str(r[6])) else '$'+str(r[6])
            emit(f'|{r[5]}|[{ref}]({r[9]})|{r[2]}|{unit}|${r[7]}|{r[10].replace(stockmark,"")}|')
    alltotal=full(estimate(purchase,True))[-1]
    emit(f'\nIf all listed supplies are missing, estimate {cash(alltotal)} remaining and {cash(alltotal+PAID)} including the paid orders. Includes a third checkout for Home Depot pickup and heavier DigiKey shipment. See [per-order estimates](Delivered.csv).')
