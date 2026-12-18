// usage: node md2html.mjs <report.md> <out.html> <node_modules dir>
import fs from 'node:fs'; import path from 'node:path'; import { createRequire } from 'node:module';
const [src, out, nm] = process.argv.slice(2);
const req = createRequire(path.join(nm, 'x.js'));
const katex = req('katex'); const md = req('markdown-it')({ html: true, typographer: false });
let text = fs.readFileSync(src, 'utf8'); const math = [];
const keep = (tex, display) => { math.push(katex.renderToString(tex, { displayMode: display, throwOnError: false, output: 'html' })); return `MATHX${math.length - 1}X`; };
text = text.replace(/\$\$([\s\S]+?)\$\$/g, (_, t) => '\n\n' + keep(t, true) + '\n\n');
text = text.replace(/(?<![\\$])\$([^$\n]+?)\$/g, (_, t) => keep(t, false));
let body = md.render(text).replace(/<p>MATHX(\d+)X<\/p>/g, (_, i) => `<div class="eq">${math[i]}</div>`).replace(/MATHX(\d+)X/g, (_, i) => math[i]);
body = body.replace(/<p><img src="([^"]+)" alt="([^"]*)"><\/p>/g, '<figure><img src="$1" alt="$2"><figcaption>$2</figcaption></figure>');
const base = 'file:///' + path.dirname(path.resolve(src)).replace(/\\/g, '/') + '/';
const css = 'file:///' + path.join(nm, 'katex/dist/katex.min.css').replace(/\\/g, '/');
fs.writeFileSync(out, `<!DOCTYPE html><html><head><meta charset="utf-8"><base href="${base}"><link rel="stylesheet" href="${css}"><style>
body{font:10.5pt/1.45 "Segoe UI",Arial,sans-serif;color:#111;max-width:180mm;margin:auto}
h1{font-size:20pt;margin-top:0}h2{font-size:15pt;border-bottom:1px solid #999;padding-bottom:2px;margin-top:1.6em;break-after:avoid}
h3{font-size:12pt;break-after:avoid}table{border-collapse:collapse;margin:.6em 0;font-size:9.5pt;break-inside:avoid}
th,td{border:1px solid #aaa;padding:3px 6px;vertical-align:top}th{background:#eee}td:first-child{white-space:nowrap}
figure{margin:.8em 0;text-align:center;break-inside:avoid}figure img{max-width:100%;max-height:120mm}
figcaption{font-size:9pt;color:#444;font-style:italic}.eq{overflow-x:auto;break-inside:avoid}
code{font-family:Consolas,monospace;font-size:9pt;background:#f3f3f3;padding:0 2px}pre{background:#f6f6f6;padding:6px;font-size:8.5pt;break-inside:avoid;white-space:pre-wrap}
pre code{background:none}hr{border:0;border-top:1px solid #ccc}blockquote{border-left:3px solid #ccc;margin-left:0;padding-left:10px;color:#333}
</style></head><body>${body}</body></html>`);
console.log('ok', math.length, 'equations');
