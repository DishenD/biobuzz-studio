// Reads a Pedro 3 Constants.java. Only values that are really in the file are changed.
import type { RobotProfile } from '../robot';
const N = String.raw`(-?[\d.]+(?:[eE]-?\d+)?)`;
export function importConstants(text: string, r: RobotProfile): { robot: RobotProfile; found: string[]; missing: string[] } {
  const src = text.replace(/\/\*[\s\S]*?\*\//g, '').replace(/\/\/[^\n]*/g, ''), found: string[] = [], missing: string[] = [];
  const p: any = { ...r.pedro }, loc = { ...r.loc }, sources = { ...r.sources }; const g = (re: string) => new RegExp(re).exec(src);
  const vars = new Map([...src.matchAll(new RegExp(String.raw`Controller\s+(\w+)\s*=\s*Controller\.proportional\(${N}\)`, 'g'))].map((m) => [m[1], +m[2]]));
  const val = (e: string) => vars.get(e) ?? +(new RegExp(N).exec(e)?.[1] ?? NaN);
  const one = (key: string, java: string, wrap = '') => { const m = g(String.raw`\b${java}\.set\(\s*${wrap}${N}`); if (m) { p[key] = +m[1]; found.push(java); } return !!m; };
  for (const [a, b, java] of [['forwardKp', 'forwardKpSecondary', 'forwardTranslational'], ['strafeKp', 'strafeKpSecondary', 'strafeTranslational']]) {
    const m = g(String.raw`${java}\.set\(\s*Controller\.piecewise\((\w+|Controller\.proportional\([^)]*\))\)\.put\(${N}\s*,\s*(\w+|Controller\.proportional\([^)]*\))\)`), s = g(String.raw`${java}\.set\(\s*Controller\.proportional\(${N}`);
    if (m) { p[b] = val(m[1]); p.piecewiseThreshold = +m[2]; p[a] = val(m[3]); found.push(java); } else if (s) { p[a] = p[b] = +s[1]; found.push(java); } else missing.push(java);
  }
  if (!one('headingKp', 'headingFeedback', String.raw`Controller\.proportional\(`)) missing.push('headingFeedback'); one('headingKs', 'headingStaticFF', String.raw`Controller\.staticFeedforward\(`);
  if (!one('coastKv', 'coast', String.raw`Controller\.proportionalFeedforward\(`)) missing.push('coast'); if (!one('brakeKv', 'brake', String.raw`Controller\.proportionalFeedforward\(`)) missing.push('brake');
  for (const [k, j, w] of [['headingBrake', 'headingBrakeCoefficients', 'Vector2D.cartesian'], ['linearBrake', 'linearBrakeCoefficients', 'Matrix.diag'], ['quadraticBrake', 'quadraticBrakeCoefficients', 'Matrix.diag']]) { const m = g(String.raw`${j}\.set\(\s*${w.replace('.', '\\.')}\(${N}\s*,\s*${N}`); if (m) { p[k] = [+m[1], +m[2]]; found.push(j); } else missing.push(j); }
  for (const [k, j] of [['maxForwardVelocity', 'maxAchievableForwardVelocity'], ['maxStrafeVelocity', 'maxAchievableStrafeVelocity'], ['naturalForwardDecel', 'naturalForwardDeceleration'], ['naturalStrafeDecel', 'naturalStrafeDeceleration']]) if (!one(k, j)) missing.push(j);
  for (const [k, j] of [['maxPathSpeed', 'maxPathSpeed'], ['maxVelocityConstraint', 'maxVelocityConstraint'], ['maxAccelerationConstraint', 'maxAccelerationConstraint'], ['maxDecelerationConstraint', 'maxDecelerationConstraint'], ['maxDecelerationScale', 'maxDecelerationScale'], ['coastDownToVelocity', 'coastDownToVelocity'], ['brakeAggression', 'brakeAggression'], ['maxBrakingPower', 'maxBrakingPower'], ['headingDriveRatio', 'headingDriveRatio'], ['holdTranslationalScale', 'holdPointTranslationalScaling'], ['holdHeadingScale', 'holdPointHeadingScaling'], ['tConstraint', 'parametricTConstraint'], ['headingConstraint', 'headingConstraint'], ['translationalConstraint', 'translationalConstraint'], ['velocityConstraint', 'velocityConstraint'], ['timeoutMs', 'timeoutConstraint'], ['translationalTolerance', 'translationalDeviationTolerance'], ['minCorrection', 'minCorrectionDistance'], ['powerThreshold', 'powerThreshold']]) one(k, j);
  for (const [k, j] of [['brakeAtEnd', 'brakeAtEnd'], ['pathSkip', 'pathSkip'], ['cosineScale', 'cosineScale'], ['holdEnd', 'holdEnd']]) { const m = g(String.raw`\b${j}\.set\((true|false)`); if (m) { p[k] = m[1] === 'true'; found.push(j); } }
  const x = g(String.raw`xPodOffset\.set\(${N}`), y = g(String.raw`yPodOffset\.set\(${N}`);
  if (x && y) { loc.parallelOffset = +x[1]; loc.perpOffset = +y[1]; loc.type = 'pinpoint'; sources.loc = 'user'; found.push('xPodOffset', 'yPodOffset'); }
  if (/SWINGARM_POD/.test(src)) { loc.podDiameter = 32 / 25.4; found.push('podType'); } if (/4_BAR_POD/.test(src)) { loc.podDiameter = 32 / 25.4; found.push('podType'); }
  const robot: RobotProfile = { ...r, pedro: p, loc, sources, pedroSource: missing.length ? `Constants.java, missing: ${missing.join(', ')}` : 'Constants.java' };
  if (!missing.includes('maxAchievableForwardVelocity') && !missing.includes('maxAchievableStrafeVelocity')) { robot.measuredForward = p.maxForwardVelocity; robot.measuredStrafe = p.maxStrafeVelocity; sources.speed = 'user'; }
  if (!missing.includes('naturalForwardDeceleration') && !missing.includes('naturalStrafeDeceleration')) { robot.coastDecelForward = p.naturalForwardDecel; robot.coastDecelStrafe = p.naturalStrafeDecel; sources.coast = 'user'; }
  if (!found.length) throw new Error('No Pedro settings were found in this file.');
  return { robot, found, missing };
}
