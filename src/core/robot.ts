import type { ForesightConstants } from './pedro/foresight';
import { PEDRO_DEFAULTS } from './pedro/foresight';

export type Source = 'manufacturer' | 'user' | 'estimated';
export type MotorSpec = { id: string; maker: string; model: string; type: string; rpm: number; stallNm: number; stallA: number; ticksPerRev: number; ratio: number; source: Source; url?: string };
const KGCM = 0.0980665;
const gb = (ratio: number, rpm: number, kgcm: number, ppr: number, slug: string): MotorSpec => ({ id: `gobilda-${rpm}`, maker: 'goBILDA', model: `5203 Yellow Jacket ${ratio}:1`, type: 'Brushed DC, planetary', rpm, stallNm: +(kgcm * KGCM).toFixed(4), stallA: 9.2, ticksPerRev: ppr, ratio, source: 'manufacturer', url: slug });
/** Read from the manufacturers' pages on 2026-12-23. Values are at the gearbox output shaft, at 12 V. */
export const MOTORS: MotorSpec[] = [
  gb(5.2, 1150, 7.9, 145.1, 'https://core-electronics.com.au/5203-series-yellow-jacket-planetary-gear-motor-521-ratio-24mm-length-8mm-rex-shaft-1150-rpm-33-5v-encoder.html'),
  gb(13.7, 435, 18.7, 384.5, 'https://www.gobilda.com/5203-series-yellow-jacket-planetary-gear-motor-13-7-1-ratio-24mm-length-8mm-rex-shaft-435-rpm-3-3-5v-encoder/'),
  gb(19.2, 312, 24.3, 537.7, 'https://www.gobilda.com/5203-series-yellow-jacket-planetary-gear-motor-19-2-1-ratio-24mm-length-8mm-rex-shaft-312-rpm-3-3-5v-encoder/'),
  gb(26.9, 223, 38.0, 751.8, 'https://core-electronics.com.au/5203-series-yellow-jacket-planetary-gear-motor-2691-ratio-24mm-length-8mm-rex-shaft-223-rpm-33-5v-encoder.html'),
  { id: 'rev-hd-bare', maker: 'REV Robotics', model: 'HD Hex, no gearbox (set the ratio yourself)', type: 'Brushed DC', rpm: 6000, stallNm: 0.105, stallA: 8.5, ticksPerRev: 28, ratio: 1, source: 'manufacturer', url: 'https://docs.revrobotics.com/duo-build/motion/motors/hd-hex-motor' },
];
export type Wheel = { name: string; x: number; y: number; diameter: number; width: number; rollerDeg: number; motorId: string; externalRatio: number; reversed: boolean };
export type DriveType = 'mecanum' | 'tank' | 'xdrive';
export type LocalizerType = 'pinpoint' | 'threeWheel' | 'motorEncoders' | 'perfect';
export type RobotProfile = {
  id: string; name: string; color: string;
  length: number; width: number; height: number; weightLb: number; // robot front is +x, left is +y, inches
  bodyOffset: [number, number]; // centre of the body relative to the tracked point
  lowFrontDepth: number; lowFrontHeight: number; // front part that is only this tall (0 = none)
  com: [number, number, number]; inertiaScale: number;
  drive: DriveType; wheels: Wheel[]; motors: MotorSpec[]; efficiency: number; maxCurrentA: number | null;
  wheelFriction: number; wheelMaterial: string; wallFriction: number; tankScrub: number;
  coastDecelForward: number; coastDecelStrafe: number; angularFrictionScale: number;
  measuredForward: number | null; measuredStrafe: number | null; maxAccel: number | null; maxDecel: number | null; maxAngularVel: number | null; maxAngularAccel: number | null;
  batteryV: number; batteryR: number; loopHz: number;
  loc: { type: LocalizerType; parallelOffset: number; perpOffset: number; podTrack: number; podDiameter: number; podTicks: number; podReversed: boolean; hz: number; positionNoise: number; headingNoiseDeg: number; headingDriftDegPerMin: number; imuModel: string; imuOrientation: string; imuOffsetDeg: number; scaleErrorPct: number; offsetErrorIn: number };
  pedro: ForesightConstants; pedroSource: string;
  sources: Record<string, Source>; // anything not listed here is an estimate and is shown as one
  modelScale: number; modelOffset: [number, number, number]; modelRotation: [number, number, number];
};
export const wheelsFor = (wheelbase: number, track: number, diameter: number, motorId: string, drive: DriveType): Wheel[] =>
  (['Front left', 'Front right', 'Back left', 'Back right'] as const).map((name, i) => ({ name, x: (i < 2 ? 1 : -1) * wheelbase / 2, y: (i % 2 === 0 ? 1 : -1) * track / 2, diameter, width: 1.5, rollerDeg: drive === 'tank' ? 0 : [-45, 45, 45, -45][i], motorId, externalRatio: 1, reversed: false }));

export function newRobot(name = 'New robot'): RobotProfile {
  return {
    id: Math.random().toString(36).slice(2), name, color: '#8b95a7', length: 18, width: 18, height: 18, weightLb: 30, bodyOffset: [0, 0], lowFrontDepth: 0, lowFrontHeight: 3.5,
    com: [0, 0, 5], inertiaScale: 1, drive: 'mecanum', wheels: wheelsFor(13, 14, 4.09, 'gobilda-435', 'mecanum'), motors: MOTORS, efficiency: 0.85, maxCurrentA: null,
    wheelFriction: 0.9, wheelMaterial: 'Rubber rollers on foam tile', wallFriction: 0.3, tankScrub: 0.35, coastDecelForward: 35, coastDecelStrafe: 60, angularFrictionScale: 1,
    measuredForward: null, measuredStrafe: null, maxAccel: null, maxDecel: null, maxAngularVel: null, maxAngularAccel: null, batteryV: 12, batteryR: 0, loopHz: 50,
    loc: { type: 'pinpoint', parallelOffset: 0, perpOffset: 0, podTrack: 12, podDiameter: 1.2598, podTicks: 2000, podReversed: false, hz: 200, positionNoise: 0, headingNoiseDeg: 0, headingDriftDegPerMin: 0, imuModel: '', imuOrientation: 'Flat, logo up', imuOffsetDeg: 0, scaleErrorPct: 0, offsetErrorIn: 0 },
    pedro: { ...PEDRO_DEFAULTS, forwardKp: 0.3, forwardKpSecondary: 0.15, strafeKp: 0.4, strafeKpSecondary: 0.2, headingKp: 4, coastKv: 0.014, brakeKv: 0.012, headingBrake: [0.07, 0.005], linearBrake: [0.14, 0.1], quadraticBrake: [0.0008, 0.0012], maxForwardVelocity: 70, maxStrafeVelocity: 55, naturalForwardDecel: 35, naturalStrafeDecel: 60 },
    pedroSource: 'Example values, not your robot. Import your Constants.java.', sources: {}, modelScale: 1, modelOffset: [0, 0, 0], modelRotation: [0, 0, 0],
  };
}
