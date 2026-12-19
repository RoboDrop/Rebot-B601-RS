import {rolldown} from 'rolldown';
import {readFile,writeFile} from 'node:fs/promises';
import {fileURLToPath} from 'node:url';
import {gzipSync} from 'node:zlib';
process.chdir(fileURLToPath(new URL('..',import.meta.url)));
const job=await rolldown({input:'source/viewer.js'});
const {output:[chunk]}=await job.generate({format:'iife',minify:true});
const license=await readFile('../../../node_modules/three/LICENSE','utf8');
const page=(await readFile('source/frame.html','utf8')).replace('__BYTES__',gzipSync(await readFile('Jubilee_V53.glb')).toString('base64'))
 .replace('__LAYOUT__',await readFile('evidence/layout.json','utf8')).replace('__CODE__',()=> '/* Three.js\n'+license+'*/\n'+chunk.code.replaceAll('</script','<\\/script'));
await writeFile('Explorer.html',page);await job.close();
