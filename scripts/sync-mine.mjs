// copies the team's current autos out of the robot project (read only there) so the studio shows the newest version
import { copyFileSync, existsSync, mkdirSync, readFileSync, writeFileSync } from 'fs';
import { createHash } from 'crypto';
import { join } from 'path';
import { homedir } from 'os';
const T = homedir().replaceAll('\\', '/') + '/FTCMidnight2027/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/', src = ['pedro/Constants.java', ...['ThreeTipAuto', 'ThreeTipAutoPaths', 'BlueThreeTipAuto', 'BlueThreeTipAutoPaths'].map((n) => `autonomous/${n}.java`)];
const opt = ['ThreeTipFaster', 'ThreeTipStartLoaded'].flatMap((n) => [`${n}.java`, `${n}Paths.java`]); // trial versions, studio only
if (!existsSync(T)) process.exit(0);
const y = [2.8, 5.6, 8.4, 11.2], balls = { ThreeTipAuto: y.map((v) => ({ x: 65.1, y: v })), BlueThreeTipAuto: y.map((v) => ({ x: 78.9, y: 144 - v })), ThreeTipFaster: y.map((v) => ({ x: 65.1, y: v })) };
const text = readFileSync('public/mine/robot.json') + JSON.stringify(balls) + src.map((f) => readFileSync(T + f, 'utf8')).join('') + opt.map((f) => readFileSync('options/' + f, 'utf8')).join(''), version = createHash('sha1').update(text).digest('hex').slice(0, 5), files = ['robot.json', ...src.map((f) => f.split('/')[1]), ...opt];
for (const d of ['public/mine', 'dist/mine']) { if (d[0] === 'd' && !existsSync('dist')) continue; mkdirSync(d, { recursive: true }); for (const f of src) copyFileSync(T + f, join(d, f.split('/')[1])); for (const f of opt) copyFileSync('options/' + f, join(d, f)); if (d[0] === 'd') copyFileSync('public/mine/robot.json', join(d, 'robot.json')); writeFileSync(join(d, 'index.json'), JSON.stringify({ version, files, balls }, null, 1)); }
