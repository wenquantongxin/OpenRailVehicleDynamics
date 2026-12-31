import { build } from 'vite';
import react from '@vitejs/plugin-react';
import { fileURLToPath } from 'node:url';
import { copyFile, writeFile } from 'node:fs/promises';
import { resolve } from 'node:path';
process.chdir(fileURLToPath(new URL('..', import.meta.url)));
const outDir = resolve('../vehicle_modeling_ios/ModelingWeb');
// A classic single script also loads from a local file origin without a server.
await build({
  configFile: false, plugins: [react()], publicDir: false, base: './',
  define: { 'process.env.NODE_ENV': JSON.stringify('production') },
  build: { outDir, emptyOutDir: true, target: 'safari18', sourcemap: false,
    lib: { entry: 'src/mount_vehicle_modeling_interface.tsx', name: 'Modeling',
      formats: ['iife'], fileName: () => 'modeling.js', cssFileName: 'modeling' } },
});
await copyFile('../vehicle_modeling_ios/ios.css', resolve(outDir, 'ios.css'));
await writeFile(resolve(outDir,'index.html'), `<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8"/>
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover"/>
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; script-src 'self'; style-src 'self' 'unsafe-inline'; img-src 'self' data: blob:; connect-src 'none'; form-action 'none'; base-uri 'none'"/>
<meta name="orvd-start" content="starting_point=GZ18"/>
<title>掌上动力学</title>
<link rel="stylesheet" href="modeling.css"/>
<link rel="stylesheet" href="ios.css"/>
<script defer src="modeling.js"></script>
</head>
<body><div id="root"></div></body></html>`);
