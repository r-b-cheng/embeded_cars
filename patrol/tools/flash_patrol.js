// Flash patrol firmware via TI CCS Scripting (Windows/Linux).
// Run: "D:\2026_2027Semastor\embeded\IDE\ccs\scripting\run.bat" patrol\tools\flash_patrol.js
// Optional: set PATROL_IMAGE=<absolute-or-relative path> to flash another binary.
const fs = require('node:fs');
const path = require('node:path');
const os = require('node:os');
const crypto = require('node:crypto');
const root = path.resolve(__dirname, '..');
const local = path.join(root, 'local');
const image = process.env.PATROL_IMAGE || path.join(root, 'dist/patrol-fusion-ap.bin');
const sha256 = f => crypto.createHash('sha256').update(fs.readFileSync(f)).digest('hex');
const stamp = new Date().toISOString().replace(/[:.]/g, '-');
fs.mkdirSync(local, { recursive: true });
const backups = path.join(local, 'backups');
fs.mkdirSync(backups, { recursive: true });
/* The CCS debug server cannot open paths with non-ASCII characters on Windows,
   so mirror every DS-touched file into an ASCII-only temp working directory. */
const work = fs.mkdtempSync(path.join(os.tmpdir(), 'patrol-flash-'));
const ccxml = path.join(work, 'target.ccxml');
fs.copyFileSync(path.join(__dirname, 'target.ccxml'), ccxml);
const workImage = path.join(work, 'image.bin');
const backupTmp = path.join(work, 'backup.bin');
const LOG_PAGE = 0x3f800, LOG_BYTES = 0x800; /* last two 1 KiB event-log pages */
const logPages = path.join(work, 'flash_log_pages.bin');
const readback = path.join(work, 'flash_readback.bin');

if (!fs.existsSync(image)) throw new Error('Firmware image not found: ' + image);
const imageData = fs.readFileSync(image);
if (imageData.length === 0 || imageData.length % 4 !== 0) throw new Error('Bad image size: ' + imageData.length);
fs.writeFileSync(workImage, imageData);

const ds = initScripting({ logFile: path.join(work, 'flash_debugserver.log') });
ds.setScriptingTimeout(120000);
/* CCS 12.8 scripting does not expose a global sleep; block synchronously. */
const sleep = ms => Atomics.wait(new Int32Array(new SharedArrayBuffer(4)), 0, 0, ms);
let session;
try {
    ds.configure(ccxml);
    session = ds.openSession(/CORTEX_M4/i);
    session.target.connect();
    session.target.halt();
    const did1 = session.memory.readOne(0x400fe004n, 32);
    if (did1 !== 0x10a1606cn) throw new Error('Unexpected MCU; this image targets TM4C123GH6PM');

    session.memory.saveBinary(0n, 0x10000, backupTmp);
    const backupData = fs.readFileSync(backupTmp);
    if (backupData.length !== 0x40000) throw new Error('Expected complete 256 KiB backup');
    const backup = path.join(backups, `tm4c123_${stamp}.bin`);
    fs.writeFileSync(backup, backupData);
    fs.writeFileSync(logPages, backupData.slice(LOG_PAGE, LOG_PAGE + LOG_BYTES));
    const record = { stamp, image, image_sha256: sha256(image), backup, backup_sha256: sha256(backup), status: 'backed_up' };
    fs.writeFileSync(path.join(local, 'last_flash.json'), JSON.stringify(record, null, 2) + '\n');

    /* Each loadBinaryProgram call re-erases the whole flash on this device,
       so batch image + preserved log pages into one multi-load: only the
       first load erases, the second only programs. */
    session.flash.multiLoadStart();
    try {
        session.memory.loadBinaryProgram(workImage, 0n);
        session.memory.verifyBinaryProgram(workImage, 0n);
        session.memory.loadBinaryProgram(logPages, BigInt(LOG_PAGE));
        session.memory.verifyBinaryProgram(logPages, BigInt(LOG_PAGE));
    } finally {
        session.flash.multiLoadEnd();
    }

    session.memory.saveBinary(0n, 0x10000, readback);
    const data = fs.readFileSync(readback);
    if (Buffer.compare(imageData, data.slice(0, imageData.length))) throw new Error('Image readback mismatch');
    if (Buffer.compare(backupData.slice(LOG_PAGE, LOG_PAGE + LOG_BYTES), data.slice(LOG_PAGE, LOG_PAGE + LOG_BYTES))) throw new Error('Log pages were not preserved');
    record.status = 'verified_readback';
    fs.writeFileSync(path.join(local, 'last_flash.json'), JSON.stringify(record, null, 2) + '\n');

    session.target.reset('System Reset');
    if (session.target.isHalted()) session.target.run(false);
    sleep(1000);
    session.target.halt();
    const cfsr = Number(session.memory.readOne(0xe000ed28n, 32));
    const hfsr = Number(session.memory.readOne(0xe000ed2cn, 32));
    if (cfsr !== 0 || hfsr !== 0) throw new Error('CPU fault after reset: CFSR=' + cfsr + ' HFSR=' + hfsr);
    const cvrA = Number(session.memory.readOne(0xe000e018n, 32));
    if (session.target.isHalted()) session.target.run(false);
    sleep(300);
    session.target.halt();
    const cvrB = Number(session.memory.readOne(0xe000e018n, 32));
    if (cvrA === cvrB) throw new Error('Core is not executing (SysTick value frozen)');
    record.status = 'verified_boot';
    record.boot = { cfsr, hfsr, systick_cvr_before: cvrA, systick_cvr_after: cvrB };
    fs.writeFileSync(path.join(local, 'last_flash.json'), JSON.stringify(record, null, 2) + '\n');
    console.log('FLASH_VERIFIED=' + JSON.stringify(record.boot));

    session.target.reset('System Reset');
    if (session.target.isHalted()) session.target.run(false);
    session.target.disconnect();
} finally {
    ds.shutdown();
}
