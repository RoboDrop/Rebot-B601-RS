const LABEL_SCHEMA='j2-j4-rigid-v2',POWERED_JOINTS=['J2','J3','J4'];
function migratePhoto(source){
 const p=structuredClone(source);if(p.label_schema===LABEL_SCHEMA)return p;if(p.label_schema)throw Error('Unknown photo label schema');
 for(const f of Object.values(p.features||{})){const old=f.label;if(old==='J4'||old==='J5'){f.legacy_label=old;f.label=old==='J4'?'R34':'J4';}if(f.label==='R34'){f.role='reference';f.identity='rigid-link feature; not a URDF joint';}}
 const removed=new Set(Object.entries(p.features||{}).filter(([,f])=>f.generated==='joint-connections'||f.joint_center_ids?.some(i=>p.features[i]?.label==='R34')).map(([id])=>id));
 p.legacy_features??={};for(const id of removed){p.legacy_features[id]=p.features[id];delete p.features[id];}
 const prior=p.measurements||[];p.measurements=prior.filter(m=>m.generated!=='joint-connections'&&!m.ids?.some(i=>removed.has(i)||['J4','J5'].includes(p.features[i]?.legacy_label)));
 p.legacy_measurements=[...(p.legacy_measurements||[]),...prior.filter(m=>!p.measurements.includes(m))];p.label_schema=LABEL_SCHEMA;return p;
}
