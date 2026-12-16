// crude undefined-identifier check: every referenced name must be declared somewhere in the file or be a known global
const acorn=require('internal/deps/acorn/acorn/dist/acorn'),walk=require('internal/deps/acorn/acorn-walk/dist/walk');
const fs=require('fs'),src=fs.readFileSync(process.argv[2],'utf8');
const ast=acorn.parse(src,{ecmaVersion:2022,allowAwaitOutsideFunction:true});
const decl=new Set(),refs=new Map();
const pat=(p)=>{if(!p)return;if(p.type==='Identifier')decl.add(p.name);else if(p.type==='ObjectPattern')p.properties.forEach(q=>pat(q.value||q.argument));else if(p.type==='ArrayPattern')p.elements.forEach(pat);else if(p.type==='AssignmentPattern')pat(p.left);else if(p.type==='RestElement')pat(p.argument)};
walk.full(ast,n=>{
 if(n.type==='VariableDeclarator')pat(n.id);
 if(n.type==='FunctionDeclaration'||n.type==='FunctionExpression'||n.type==='ArrowFunctionExpression'){if(n.id)decl.add(n.id.name);n.params.forEach(pat)}
 if(n.type==='ClassDeclaration'&&n.id)decl.add(n.id.name);
 if(n.type==='CatchClause'&&n.param)pat(n.param);
});
walk.fullAncestor(ast,(n,st,anc)=>{if(n.type!=='Identifier')return;const p=anc[anc.length-2];if(!p)return;
 if((p.type==='MemberExpression'&&p.property===n&&!p.computed)||(p.type==='Property'&&p.key===n&&!p.computed&&!p.shorthand)||(p.type==='MethodDefinition'&&p.key===n)||p.type==='LabeledStatement'||p.type==='BreakStatement'||p.type==='ContinueStatement')return;
 if(p.type==='VariableDeclarator'&&p.id===n)return;
 refs.set(n.name,(refs.get(n.name)||0)+1)});
const G=new Set('undefined NaN Infinity Math JSON Object Array Number String Boolean Date Promise Set Map WeakMap Symbol Error TypeError Float32Array Float64Array Int32Array Uint32Array Uint8Array Uint8ClampedArray Int8Array Int16Array Uint16Array ArrayBuffer DataView SharedArrayBuffer document window navigator location localStorage sessionStorage performance console setTimeout clearTimeout setInterval clearInterval requestAnimationFrame fetch Blob URL URLSearchParams Image Audio AudioContext AudioWorkletNode Worker TextDecoder TextEncoder BABYLON JB self isSecureContext addEventListener parseInt parseFloat isNaN isFinite arguments eval Reflect Proxy WebAssembly HTMLElement MessageChannel globalThis structuredClone process require module exports define importScripts postMessage onmessage'.split(' '));
const miss=[...refs].filter(([k])=>!decl.has(k)&&!G.has(k));console.log(miss.length?'UNDECLARED: '+miss.map(a=>a.join('x')).join(' '):'no undeclared identifiers');
