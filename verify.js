import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import {
  DEFAULT_CAD_PARAMS,
  evaluateKinematicPipeline,
  integratePoseSE2,
  computeSimultaneousCapability,
  runConsistencyVerificationSuite,
} from "./src/kinematics.js";

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const html = fs.readFileSync(path.join(__dirname, "index.html"), "utf8");
const appJs = fs.readFileSync(path.join(__dirname, "src/app.js"), "utf8");

// 1. Check all DOM IDs referenced by app.js exist in index.html
const ids = [...appJs.matchAll(/getElementById\(["']([^"']+)["']\)/g)].map((m) => m[1]);
const missingIds = ids.filter((id) => !html.includes(`id="${id}"`));
console.log(`[1] DOM ID Check: ${ids.length} IDs checked, missing = ${missingIds.length}`);
if (missingIds.length > 0) {
  throw new Error("Missing DOM IDs: " + missingIds.join(", "));
}

// 2. Check GLB binary integrity & articulated hierarchy
const glb = fs.readFileSync(path.join(__dirname, "public/models/tri_base.glb"));
const magic = glb.toString("ascii", 0, 4);
const version = glb.readUInt32LE(4);
const totalLen = glb.readUInt32LE(8);
const jsonLen = glb.readUInt32LE(12);
const gltf = JSON.parse(glb.toString("utf8", 20, 20 + jsonLen));
console.log(
  `[2] GLB Check: magic=${magic}, v=${version}, exactBytes=${totalLen === glb.length}, nodes=${gltf.nodes.map((n) => n.name).join(",")}`
);

// 3. Run 1000-sample Monte Carlo Consistency Verification
const suite = runConsistencyVerificationSuite(DEFAULT_CAD_PARAMS, 1000);
console.log(`[3] Monte Carlo Consistency (N=1000): passed=${suite.passed}`);
console.log(`    ||J_FK * J_IK - I_3||_F = ${suite.jIdentityErr.toExponential(3)}`);
console.log(`    ||R^T(psi)R(psi) - I_3||_F = ${suite.maxRotOrthogonalityErr.toExponential(3)}`);
console.log(`    Max Earth Round-Trip Error = ${suite.maxEarthRoundTripErr.toExponential(3)} (RMS = ${suite.rmsEarthErr.toExponential(3)})`);
console.log(`    Uniform Max Heading Error  = ${suite.maxUniformDirErrDeg.toFixed(6)} deg`);
console.log(`    Naive Clamp Heading Error  = mean ${suite.meanClampDirErrDeg.toFixed(2)} deg, max ${suite.maxClampDirErrDeg.toFixed(2)} deg`);

// 4. Verify Field-Centric Simultaneous Translation + Rotation Trajectory (dt = 1ms x 1000 = 1.0s)
let pose = [0, 0, 0];
for (let k = 0; k < 1000; k++) {
  const diag = evaluateKinematicPipeline({
    inputFrame: "earth",
    cmd: [0.6, 0.0, 2.5],
    psi: pose[2],
    limitMode: "uniform",
  });
  pose = integratePoseSE2(pose, diag.xiBActual, 0.001);
}
console.log(
  `[4] Simultaneous Spin+Translate 1.0s [X_dot=0.6, Y_dot=0, psi_dot=2.5]: X=${pose[0].toFixed(5)}m, Y=${pose[1].toFixed(5)}m, psi=${pose[2].toFixed(5)}rad`
);

// 5. Simultaneous Capability Envelope Summary
const cap0 = computeSimultaneousCapability(DEFAULT_CAD_PARAMS, 0);
const capKnee = computeSimultaneousCapability(DEFAULT_CAD_PARAMS, cap0.omegaBMax / 3);
const cap70 = computeSimultaneousCapability(DEFAULT_CAD_PARAMS, cap0.omegaBMax * 0.7);
console.log(`[5] Capability Polytope Summary (r=54.5mm, L=199.054mm, w_max=20 rad/s):`);
console.log(`    Pure Spin Limit omega_B,max = ${cap0.omegaBMax.toFixed(4)} rad/s`);
console.log(`    rho = 0.00 (Hexagon)        : V_iso = ${cap0.vIsoAtOmega.toFixed(4)} m/s, V_peak = ${cap0.vPeakAtOmega.toFixed(4)} m/s`);
console.log(`    rho = 0.33 (Triangle Knee)  : V_iso = ${capKnee.vIsoAtOmega.toFixed(4)} m/s, V_peak = ${capKnee.vPeakAtOmega.toFixed(4)} m/s`);
console.log(`    rho = 0.70 (Equil. Triangle): V_iso = ${cap70.vIsoAtOmega.toFixed(4)} m/s, V_peak = ${cap70.vPeakAtOmega.toFixed(4)} m/s`);

// 6. Audit built dist/ bundle for GitHub Pages relative subpath compatibility
const distDir = path.join(__dirname, "dist");
if (fs.existsSync(path.join(distDir, "index.html"))) {
  const distHtml = fs.readFileSync(path.join(distDir, "index.html"), "utf8");
  const refs = [...distHtml.matchAll(/(?:src|href)=["']([^"']+)["']/g)].map((m) => m[1]);
  const badRefs = refs.filter((r) => r.startsWith("/"));
  const missingRefs = refs.filter((r) => !fs.existsSync(path.resolve(distDir, r)));
  const cssRel = refs.find((r) => r.endsWith(".css"));
  let badFonts = [];
  let fontCount = 0;
  if (cssRel) {
    const cssText = fs.readFileSync(path.resolve(distDir, cssRel), "utf8");
    const fontRefs = [...cssText.matchAll(/url\(([^)]+)\)/g)].map((m) => m[1].replace(/["']/g, ""));
    fontCount = fontRefs.length;
    badFonts = fontRefs.filter((f) => f.startsWith("/"));
  }
  const hasGlb = fs.existsSync(path.join(distDir, "models/tri_base.glb"));
  console.log(`[6] GitHub Pages dist/ Audit: refs=${refs.join(", ")}, badLeadingSlash=${badRefs.length}, missing=${missingRefs.length}, cssFonts=${fontCount}, badFonts=${badFonts.length}, glbInDist=${hasGlb}`);
  if (badRefs.length || missingRefs.length || badFonts.length || !hasGlb) {
    throw new Error("dist/ GitHub Pages relative asset audit failed!");
  }
}
