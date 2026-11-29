// Facelet-level whole-cube rotations via 3D coordinates + relabelling (conjugation).
const FACES = 'URFDLB';
const NORMAL = { U:[0,1,0], R:[1,0,0], F:[0,0,1], D:[0,-1,0], L:[-1,0,0], B:[0,0,-1] };
const FACE_OF_NORMAL = {}; for (const f of FACES) FACE_OF_NORMAL[NORMAL[f].join(',')] = f;
// position of facelet idx (0..53)
function faceletPos(idx) {
  const face = FACES[(idx/9)|0], k = idx%9, r = (k/3)|0, c = k%3;
  switch(face){
    case 'U': return { p:[c-1, 1, r-1], n:[0,1,0] };
    case 'D': return { p:[c-1,-1, 1-r], n:[0,-1,0] };
    case 'F': return { p:[c-1, 1-r, 1], n:[0,0,1] };
    case 'B': return { p:[1-c, 1-r,-1], n:[0,0,-1] };
    case 'R': return { p:[1, 1-r, 1-c], n:[1,0,0] };
    case 'L': return { p:[-1, 1-r, c-1], n:[-1,0,0] };
  }
}
const POS = []; const KEY2IDX = new Map();
for (let i=0;i<54;i++){ const {p,n}=faceletPos(i); POS.push({p,n}); KEY2IDX.set(p.join(',')+'|'+n.join(','), i); }
const matVec = (M,v)=>[ M[0][0]*v[0]+M[0][1]*v[1]+M[0][2]*v[2], M[1][0]*v[0]+M[1][1]*v[1]+M[1][2]*v[2], M[2][0]*v[0]+M[2][1]*v[1]+M[2][2]*v[2] ];
const matMul = (A,B)=>A.map((row,i)=>[0,1,2].map(j=>A[i][0]*B[0][j]+A[i][1]*B[1][j]+A[i][2]*B[2][j]));
const matT = (M)=>M[0].map((_,j)=>M.map(row=>row[j]));
const I3=[[1,0,0],[0,1,0],[0,0,1]];
const RX=[[1,0,0],[0,0,-1],[0,1,0]]; // about x: (x,y,z)->(x,-z,y)
const RY=[[0,0,1],[0,1,0],[-1,0,0]]; // about y: (x,y,z)->(z,y,-x)
// generate 24 rotations
export const ROTATIONS=[];
{ const seen=new Set(); const q=[I3];
  while(q.length){ const M=q.shift(); const k=JSON.stringify(M); if(seen.has(k)) continue; seen.add(k); ROTATIONS.push(M); q.push(matMul(RX,M), matMul(RY,M)); } }
// For rotation M: rotated string s' where s'[j] = relabel( s[i] ), facelet i moves to j under M.
// relabel: a colour letter naming face with normal v becomes the face whose normal is M v.
export function rotationMaps(M){
  const perm = new Array(54); // perm[j] = i (source index for target j)
  for (let i=0;i<54;i++){ const {p,n}=POS[i]; const p2=matVec(M,p), n2=matVec(M,n); const j=KEY2IDX.get(p2.join(',')+'|'+n2.join(',')); perm[j]=i; }
  const relabel = {}; for (const f of FACES) relabel[f]=FACE_OF_NORMAL[matVec(M,NORMAL[f]).join(',')];
  return { perm, relabel };
}
export function applyRotation(s, M){
  const {perm, relabel}=rotationMaps(M); let out='';
  for (let j=0;j<54;j++) out += relabel[s[perm[j]]];
  return out;
}
// move mapping back: solution move face letter X in rotated frame -> original frame face
export function moveFaceBack(X, M){
  const Minv = matT(M); return FACE_OF_NORMAL[matVec(Minv, NORMAL[X]).join(',')];
}
