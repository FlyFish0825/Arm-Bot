import { readFile, writeFile, mkdir, rename } from 'node:fs/promises';
import { dirname, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { gzipSync } from 'node:zlib';
import { build } from 'esbuild';

const here = dirname(fileURLToPath(import.meta.url));
const repo = resolve(here, '../..');
const school = resolve(repo, 'models/school');
const output = resolve(repo, 'build/capsule-editor/index.html');
const xml = await readFile(resolve(school, 'school.xml'), 'utf8');
const sceneXml = await readFile(resolve(school, 'scene.xml'), 'utf8');
const stls = {};
for (const match of xml.matchAll(/<mesh\s[^>]*name="([^"]+)"[^>]*file="([^"]+)"[^>]*\/>/g)) {
    const [, name, path] = match;
    const file = await readFile(resolve(school, path));
    stls[name] = gzipSync(file, { level: 9 }).toString('base64');
}
if (!Object.keys(stls).length) throw new Error('学校模型中没有找到 STL 资源。');

const profile = await readFile(resolve(repo, 'src/collision/school_capsule_profile.hpp'), 'utf8');
const shapes = [];
const counters = new Map();
const point = text => text.split(',').map(Number);
for (const [, index, start, end, radius] of profile.matchAll(/{([1-7]),\s*{([^{}]+)},\s*{([^{}]+)},\s*([\d.]+)}/g)) {
    const serial = (counters.get(index) ?? 0) + 1;
    counters.set(index, serial);
    for (const side of ['left', 'right']) {
        const body = `${side}_arm_link${index}`;
        shapes.push({ id: `${body}_${serial}`, body, type: 'capsule', name: `胶囊 ${serial}`,
            a: point(start), b: point(end), radius: Number(radius), width: 50, height: 35,
            roll: 0, up: [0, 1, 0], visible: true });
    }
}
if (!shapes.length) throw new Error('当前胶囊参数表为空。');

const app = await build({ entryPoints: [resolve(here, 'app.js')], bundle: true, write: false,
    minify: false, target: 'es2022', format: 'iife', legalComments: 'inline' });
const html = await readFile(resolve(here, 'index.html.in'), 'utf8');
const css = await readFile(resolve(here, 'style.css'), 'utf8');
const license = await readFile(resolve(here, 'node_modules/three/LICENSE'), 'utf8');
const data = JSON.stringify({ xml, sceneXml, stls, shapes }).replaceAll('<', '\\u003c');
const js = app.outputFiles[0].text.replaceAll('</script', '<\\/script');
await mkdir(dirname(output), { recursive: true });
let rendered = html;
for (const [name, content] of Object.entries({ CSS: css, DATA: data, LICENSE: license, JS: js })) {
    const marker = `/* WORKBENCH_${name} */`;
    if (!rendered.includes(marker) || !content.trim()) throw new Error(`缺少编辑器资源 ${name}。`);
    rendered = rendered.replace(marker, () => content);
}
if (rendered.includes('/* WORKBENCH_')) throw new Error('编辑器模板含未填充的资源。');
const nextOutput = `${output}.${process.pid}.tmp`;
await writeFile(nextOutput, rendered);
await rename(nextOutput, output);
console.log(`${output} · ${Object.keys(stls).length} 个 STL · ${shapes.length} 个初始胶囊`);
