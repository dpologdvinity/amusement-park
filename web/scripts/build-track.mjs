/**
 * @file build-track.mjs
 * @brief `npm run build:track`: bake the real track with the native `trackbuild` into
 *        public/ride-of-steel.trk, and write public/ride-of-steel.expect.json with the native
 *        `calibrate --json` top speed (`maxSpeedMps`), which the integration test compares with
 *        the WASM ride. Needs `cmake --preset native-release && cmake --build --preset
 *        native-release --target trackbuild calibrate` first. Both outputs are gitignored.
 */
import { execFileSync } from 'node:child_process';
import { existsSync, mkdirSync, writeFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';

const root = fileURLToPath(new URL('../../', import.meta.url));
const publicDir = fileURLToPath(new URL('../public/', import.meta.url));
const buildDir = `${root}build/native-release/tools`;
const trackbuild = `${buildDir}/trackbuild/trackbuild`;
const calibrate = `${buildDir}/calibrate/calibrate`;

for (const exe of [trackbuild, calibrate]) {
    if (!existsSync(exe)) {
        console.error(
            `build:track: ${exe} is missing. Build it first:\n` +
                '  cmake --preset native-release && cmake --build --preset native-release ' +
                '--target trackbuild calibrate',
        );
        process.exit(1);
    }
}

const inputs = [
    '--osm',
    `${root}docs/research/osm-track.geojson`,
    '--profile',
    `${root}data/ride-of-steel/profile.json`,
];
mkdirSync(publicDir, { recursive: true });
execFileSync(trackbuild, [...inputs, '--out', `${publicDir}ride-of-steel.trk`], {
    stdio: 'inherit',
});

const scorecard = JSON.parse(execFileSync(calibrate, [...inputs, '--json'], { encoding: 'utf8' }));
if (typeof scorecard.max_speed_mps !== 'number') {
    console.error('build:track: calibrate --json reported no max_speed_mps');
    process.exit(1);
}
writeFileSync(
    `${publicDir}ride-of-steel.expect.json`,
    `${JSON.stringify({ maxSpeedMps: scorecard.max_speed_mps })}\n`,
);
console.log(`build:track: wrote public/ride-of-steel.{trk,expect.json}`);
