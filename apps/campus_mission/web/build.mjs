import {build} from 'esbuild';
import {mkdir,copyFile,readFile,writeFile,rename} from 'node:fs/promises';
import {createHash} from 'node:crypto';
await mkdir('dist',{recursive:true});
await build({entryPoints:['src/main.jsx'],bundle:true,minify:true,outfile:'dist/app.js',jsx:'automatic',loader:{'.png':'file'},assetNames:'assets/[name]-[hash]',define:{'process.env.NODE_ENV':'"production"'},legalComments:'linked'});
await copyFile('src/style.css','dist/style.css');
await copyFile('src/midnight.css','dist/midnight.css');
// Publish the entry page last; a new build must not reuse old browser assets.
const files=['app.js','style.css','midnight.css'];
const digest=createHash('sha256');
for(const file of files)digest.update(await readFile('dist/'+file));
const version=digest.digest('hex').slice(0,16);
let html=await readFile('src/index.html','utf8');
for(const file of files)html=html.replace('/'+file+'"','/'+file+'?v='+version+'"');
html=html.replace('</head>',`<meta name="campus-web-build" content="${version}"></head>`);
await writeFile('dist/index.html.tmp',html);
await rename('dist/index.html.tmp','dist/index.html');
