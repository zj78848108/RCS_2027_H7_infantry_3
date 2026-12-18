#!/usr/bin/env node
'use strict';

const http = require('http');
const net = require('net');
const fs = require('fs');
const path = require('path');
const { spawn } = require('child_process');

const PROJECT_ROOT = path.resolve(__dirname, '..', '..');
const HTTP_PORT = Number(process.env.TUNER_PORT || 8080);
const DEFAULT_TCL_HOST = process.env.OPENOCD_HOST || '127.0.0.1';
const DEFAULT_TCL_PORT = Number(process.env.OPENOCD_TCL_PORT || 6666);

// Compiler-verified offsets (arm-none-eabi-gcc 10.3.1, Cortex-M7 hard-float)
const YAW_DBG_SIZE_WORDS = 18; // 72 bytes
const DM_OFF = {
  Data_State: 34,
  Data_LastErrorState: 35,
  Data_Position: 44,
  Data_Velocity: 48,
  Data_Torque: 52,
  Data_TempMOS: 56,
  Data_TempRotor: 60,
  Data_RxCount: 68,
  angle_PID_Kp: 120,
  angle_PID_Ki: 124,
  angle_PID_Kd: 128,
  angle_PID_MaxOut: 132,
  angle_PID_DeadBand: 136,
  angle_PID_IntegralLimit: 144,
  angle_PID_CoefA: 148,
  angle_PID_CoefB: 152,
  angle_PID_Iout: 188,
  angle_PID_Output: 200,
  speed_PID_Kp: 240,
  speed_PID_Ki: 244,
  speed_PID_Kd: 248,
  speed_PID_MaxOut: 252,
  speed_PID_DeadBand: 256,
  speed_PID_IntegralLimit: 264,
  speed_PID_Iout: 308,
  speed_PID_Output: 320,
  SpeedFeedbackLPFAlpha: 368,
  NativeKd: 380,
  MaxTorqueLimit: 384,
  ClosedLoopEnable: 388,
  SpeedLoopOnly: 389,
  EnableRequested: 396,
};

const PARAM_DEFS = [
  // Bench & mode switches
  { key: 'g_gimbal_dm_bench_enable', group: 'bench', label: '台架总使能 (Bench Enable)', type: 'u8', min: 0, max: 1, step: 1, symbol: 'g_gimbal_dm_bench_enable' },
  { key: 'g_gimbal_yaw_lock_enable', group: 'bench', label: 'Yaw 闭环使能 (Yaw Lock)', type: 'u8', min: 0, max: 1, step: 1, symbol: 'g_gimbal_yaw_lock_enable' },
  { key: 'g_gimbal_yaw_test_mode', group: 'bench', label: '测试模式 (0角度/1速度/2正弦)', type: 'u8', min: 0, max: 2, step: 1, symbol: 'g_gimbal_yaw_test_mode' },
  { key: 'g_gimbal_yaw_target_deg', group: 'bench', label: '目标角度 (deg)', type: 'f32', min: -3600, max: 3600, step: 1, symbol: 'g_gimbal_yaw_target_deg' },
  { key: 'g_gimbal_yaw_target_speed_deg_s', group: 'bench', label: '纯速度目标 (deg/s)', type: 'f32', min: -300, max: 300, step: 5, symbol: 'g_gimbal_yaw_target_speed_deg_s' },
  { key: 'g_gimbal_dm_clear_err', group: 'bench', label: '清错触发 (0xFB)', type: 'u8', min: 0, max: 1, step: 1, symbol: 'g_gimbal_dm_clear_err' },
  { key: 'g_gimbal_big_pitch_deploy_enable', group: 'bench', label: '大 Pitch 展开 (Deploy Enable)', type: 'u8', min: 0, max: 1, step: 1, symbol: 'g_gimbal_big_pitch_deploy_enable' },
  { key: 'g_gimbal_big_pitch_deploy_pos', group: 'bench', label: '大 Pitch 展开目标角 (rad)', type: 'f32', min: 0.10, max: 1.50, step: 0.01, symbol: 'g_gimbal_big_pitch_deploy_pos' },
  { key: 'g_gimbal_big_pitch_ramp_rate', group: 'bench', label: '大 Pitch 上升速度 (rad/s)', type: 'f32', min: 0.3, max: 3.5, step: 0.1, symbol: 'g_gimbal_big_pitch_ramp_rate' },
  { key: 'g_gimbal_big_pitch_fold_rate', group: 'bench', label: '大 Pitch 下落速度 (rad/s)', type: 'f32', min: 0.3, max: 3.5, step: 0.1, symbol: 'g_gimbal_big_pitch_fold_rate' },
  { key: 'g_gimbal_big_pitch_hold_torque', group: 'bench', label: '大 Pitch 顶限位保持力矩 (Nm)', type: 'f32', min: 0.0, max: 3.0, step: 0.1, symbol: 'g_gimbal_big_pitch_hold_torque' },
  { key: 'g_gimbal_pitch_lock_enable', group: 'bench', label: '小 Pitch 闭环使能 (Small Pitch Lock)', type: 'u8', min: 0, max: 1, step: 1, symbol: 'g_gimbal_pitch_lock_enable' },
  { key: 'g_gimbal_pitch_target_deg', group: 'bench', label: '小 Pitch 目标角 (deg, 0=水平, 负=抬头)', type: 'f32', min: -27.0, max: 21.5, step: 0.5, symbol: 'g_gimbal_pitch_target_deg' },

  // Step 1: Speed loop (NativeKd + speed_PID.Ki)
  { key: 'yaw_native_kd', group: 'speed', label: 'NativeKd (达妙原生阻尼)', type: 'f32', min: 0, max: 4.0, step: 0.05, ptr: 'yaw_dm_motor', offset: DM_OFF.NativeKd },
  { key: 'yaw_spd_ki', group: 'speed', label: 'speed_PID.Ki (速度积分)', type: 'f32', min: 0, max: 0.3, step: 0.005, ptr: 'yaw_dm_motor', offset: DM_OFF.speed_PID_Ki },
  { key: 'yaw_spd_ilim', group: 'speed', label: 'speed_PID.IntegralLimit (Nm)', type: 'f32', min: 0, max: 2.0, step: 0.05, ptr: 'yaw_dm_motor', offset: DM_OFF.speed_PID_IntegralLimit },
  { key: 'yaw_spd_lpf', group: 'speed', label: 'SpeedFeedbackLPFAlpha', type: 'f32', min: 0.05, max: 1.0, step: 0.05, ptr: 'yaw_dm_motor', offset: DM_OFF.SpeedFeedbackLPFAlpha },
  { key: 'yaw_max_torque', group: 'speed', label: 'MaxTorqueLimit (Nm)', type: 'f32', min: 0.5, max: 6.0, step: 0.1, ptr: 'yaw_dm_motor', offset: DM_OFF.MaxTorqueLimit },

  // Step 2: Position loop
  { key: 'yaw_ang_kp', group: 'angle', label: 'angle_PID.Kp ((deg/s)/deg)', type: 'f32', min: 0, max: 25.0, step: 0.2, ptr: 'yaw_dm_motor', offset: DM_OFF.angle_PID_Kp },
  { key: 'yaw_ang_ki', group: 'angle', label: 'angle_PID.Ki', type: 'f32', min: 0, max: 5.0, step: 0.05, ptr: 'yaw_dm_motor', offset: DM_OFF.angle_PID_Ki },
  { key: 'yaw_ang_ilim', group: 'angle', label: 'angle_PID.IntegralLimit (deg/s)', type: 'f32', min: 0, max: 30.0, step: 0.5, ptr: 'yaw_dm_motor', offset: DM_OFF.angle_PID_IntegralLimit },
  { key: 'yaw_ang_deadband', group: 'angle', label: 'angle_PID.DeadBand (deg)', type: 'f32', min: 0, max: 2.0, step: 0.01, ptr: 'yaw_dm_motor', offset: DM_OFF.angle_PID_DeadBand },
  { key: 'g_gimbal_yaw_settle_bleed_en', group: 'angle', label: '停稳积分泄放开关', type: 'u8', min: 0, max: 1, step: 1, symbol: 'g_gimbal_yaw_settle_bleed_en' },

  // Step 3: Feedforward
  { key: 'g_gimbal_yaw_ff_enable', group: 'ff', label: '前馈总开关 (FF Enable)', type: 'u8', min: 0, max: 1, step: 1, symbol: 'g_gimbal_yaw_ff_enable' },
  { key: 'gimbal_yaw_vel_ff_gain', group: 'ff', label: '速度前馈增益 (vel_ff_gain)', type: 'f32', min: 0, max: 1.5, step: 0.05, symbol: 'gimbal_yaw_vel_ff_gain' },
  { key: 'gimbal_yaw_acc_ff_gain', group: 'ff', label: '惯量前馈 J_ff (acc_ff_gain)', type: 'f32', min: 0, max: 0.25, step: 0.005, symbol: 'gimbal_yaw_acc_ff_gain' },
  { key: 'g_gimbal_yaw_coulomb_ff_nm', group: 'ff', label: '库仑摩擦前馈 Kc (Nm)', type: 'f32', min: 0, max: 0.6, step: 0.01, symbol: 'g_gimbal_yaw_coulomb_ff_nm' },
  { key: 'g_gimbal_yaw_fric_vel_th_ds', group: 'ff', label: '摩擦 tanh 阈值 (deg/s)', type: 'f32', min: 1.0, max: 60.0, step: 0.5, symbol: 'g_gimbal_yaw_fric_vel_th_ds' },
  { key: 'g_gimbal_yaw_viscous_ff', group: 'ff', label: '粘滞阻尼前馈 Kv', type: 'f32', min: 0, max: 0.5, step: 0.01, symbol: 'g_gimbal_yaw_viscous_ff' },
  { key: 'g_gimbal_yaw_ff_torque_nm', group: 'ff', label: '常值附加力矩前馈 (Nm)', type: 'f32', min: -1.5, max: 1.5, step: 0.02, symbol: 'g_gimbal_yaw_ff_torque_nm' },

  // Small Pitch
  { key: 'g_gimbal_pitch_lock_enable', group: 'pitch', label: '小Pitch 闭环使能', type: 'u8', min: 0, max: 1, step: 1, symbol: 'g_gimbal_pitch_lock_enable' },
  { key: 'g_gimbal_pitch_test_mode', group: 'pitch', label: '测试模式 (0正常/1重力Kd/2速度方波/3角度波)', type: 'u8', min: 0, max: 3, step: 1, symbol: 'g_gimbal_pitch_test_mode' },
  { key: 'g_gimbal_pitch_target_deg', group: 'pitch', label: '目标角 (deg, 0=水平, 负=抬头)', type: 'f32', min: -27.0, max: 21.5, step: 0.5, symbol: 'g_gimbal_pitch_target_deg' },
  { key: 'g_gimbal_pitch_gravity_ff', group: 'pitch', label: '重力前馈 K_g (Nm)', type: 'f32', min: -3.0, max: 3.0, step: 0.02, symbol: 'g_gimbal_pitch_gravity_ff' },
  { key: 'g_gimbal_pitch_target_speed_deg_s', group: 'pitch', label: '手动速度目标 (deg/s)', type: 'f32', min: -120, max: 120, step: 5, symbol: 'g_gimbal_pitch_target_speed_deg_s' },
  { key: 'g_gimbal_pitch_speed_test_enable', group: 'pitch', label: '手动速度模式开关', type: 'u8', min: 0, max: 1, step: 1, symbol: 'g_gimbal_pitch_speed_test_enable' },
  { key: 'g_gimbal_pitch_speed_wave_amp_ds', group: 'pitch', label: 'mode=2 方波幅值 (deg/s)', type: 'f32', min: 5, max: 120, step: 5, symbol: 'g_gimbal_pitch_speed_wave_amp_ds' },
  { key: 'g_gimbal_pitch_step_low_deg', group: 'pitch', label: 'mode=3 方波低位角 (deg)', type: 'f32', min: -27, max: 0, step: 0.5, symbol: 'g_gimbal_pitch_step_low_deg' },
  { key: 'g_gimbal_pitch_step_high_deg', group: 'pitch', label: 'mode=3 方波高位角 (deg)', type: 'f32', min: -10, max: 21.5, step: 0.5, symbol: 'g_gimbal_pitch_step_high_deg' },
  { key: 'pitch_native_kd', group: 'pitch', label: 'NativeKd (达妙原生阻尼)', type: 'f32', min: 0, max: 4.0, step: 0.05, ptr: 'pitch_small_dm_motor', offset: DM_OFF.NativeKd },
  { key: 'pitch_spd_ki', group: 'pitch', label: 'speed_PID.Ki', type: 'f32', min: 0, max: 0.5, step: 0.005, ptr: 'pitch_small_dm_motor', offset: DM_OFF.speed_PID_Ki },
  { key: 'pitch_spd_ilim', group: 'pitch', label: 'speed_PID.IntegralLimit (Nm)', type: 'f32', min: 0, max: 3.0, step: 0.05, ptr: 'pitch_small_dm_motor', offset: DM_OFF.speed_PID_IntegralLimit },
  { key: 'pitch_spd_lpf', group: 'pitch', label: 'SpeedFeedbackLPFAlpha', type: 'f32', min: 0.05, max: 1.0, step: 0.05, ptr: 'pitch_small_dm_motor', offset: DM_OFF.SpeedFeedbackLPFAlpha },
  { key: 'pitch_ang_kp', group: 'pitch', label: 'angle_PID.Kp', type: 'f32', min: 0, max: 30.0, step: 0.2, ptr: 'pitch_small_dm_motor', offset: DM_OFF.angle_PID_Kp },
  { key: 'pitch_ang_ki', group: 'pitch', label: 'angle_PID.Ki', type: 'f32', min: 0, max: 5.0, step: 0.05, ptr: 'pitch_small_dm_motor', offset: DM_OFF.angle_PID_Ki },
  { key: 'pitch_ang_ilim', group: 'pitch', label: 'angle_PID.IntegralLimit (deg/s)', type: 'f32', min: 0, max: 30.0, step: 0.5, ptr: 'pitch_small_dm_motor', offset: DM_OFF.angle_PID_IntegralLimit },
  { key: 'pitch_ang_deadband', group: 'pitch', label: 'angle_PID.DeadBand (deg)', type: 'f32', min: 0, max: 2.0, step: 0.01, ptr: 'pitch_small_dm_motor', offset: DM_OFF.angle_PID_DeadBand },
  { key: 'pitch_max_torque', group: 'pitch', label: 'MaxTorqueLimit (Nm)', type: 'f32', min: 0.5, max: 6.0, step: 0.1, ptr: 'pitch_small_dm_motor', offset: DM_OFF.MaxTorqueLimit },
  { key: 'gimbal_pitch_vel_ff_gain', group: 'pitch', label: '速度前馈增益 vel_ff_gain', type: 'f32', min: 0, max: 1.5, step: 0.05, symbol: 'gimbal_pitch_vel_ff_gain' },
];

const PARAM_BY_KEY = new Map(PARAM_DEFS.map(p => [p.key, p]));

const REQUIRED_SYMBOLS = [
  'g_gimbal_yaw_dbg',
  'yaw_dm_motor',
  'g_gimbal_dm_bench_enable',
  'g_gimbal_dm_clear_err',
  'g_gimbal_big_pitch_deploy_enable',
  'g_gimbal_big_pitch_deploy_pos',
  'g_gimbal_big_pitch_ramp_rate',
  'g_gimbal_big_pitch_fold_rate',
  'g_gimbal_big_pitch_hold_torque',
  'g_gimbal_pitch_lock_enable',
  'g_gimbal_pitch_target_deg',
  'g_gimbal_yaw_lock_enable',
  'g_gimbal_yaw_test_mode',
  'g_gimbal_yaw_target_deg',
  'g_gimbal_yaw_target_speed_deg_s',
  'g_gimbal_yaw_ff_enable',
  'gimbal_yaw_vel_ff_gain',
  'gimbal_yaw_acc_ff_gain',
  'g_gimbal_yaw_coulomb_ff_nm',
  'g_gimbal_yaw_viscous_ff',
  'g_gimbal_yaw_fric_vel_th_ds',
  'g_gimbal_yaw_ff_torque_nm',
  'g_gimbal_yaw_settle_bleed_en',
  'g_dr16_ctrl_state',
  'g_dr16_vision_tracking',
  'vision_rx_count',
  'g_gimbal_big_pitch_dbg',
  'g_dr16_yaw_boot_enc_rad',
  'g_gimbal_pitch_dbg',
  'pitch_small_dm_motor',
  'g_gimbal_pitch_test_mode',
  'g_gimbal_pitch_gravity_ff',
  'g_gimbal_pitch_target_speed_deg_s',
  'g_gimbal_pitch_speed_test_enable',
  'g_gimbal_pitch_speed_wave_amp_ds',
  'g_gimbal_pitch_step_low_deg',
  'g_gimbal_pitch_step_high_deg',
  'gimbal_pitch_vel_ff_gain',
];

// -------------------- Pure JS ELF32 Symbol Parser --------------------
function parseElf32Symbols(filePath) {
  const buf = fs.readFileSync(filePath);
  if (buf.length < 52 || buf[0] !== 0x7f || buf[1] !== 0x45 || buf[2] !== 0x4c || buf[3] !== 0x46) {
    throw new Error('Not a valid ELF file');
  }
  if (buf[4] !== 1 || buf[5] !== 1) {
    throw new Error('Only 32-bit little-endian ELF is supported');
  }
  const e_shoff = buf.readUInt32LE(32);
  const e_shentsize = buf.readUInt16LE(46);
  const e_shnum = buf.readUInt16LE(48);
  const sections = [];
  for (let i = 0; i < e_shnum; i++) {
    const off = e_shoff + i * e_shentsize;
    if (off + 40 > buf.length) break;
    sections.push({
      sh_type: buf.readUInt32LE(off + 4),
      sh_offset: buf.readUInt32LE(off + 16),
      sh_size: buf.readUInt32LE(off + 20),
      sh_link: buf.readUInt32LE(off + 24),
      sh_entsize: buf.readUInt32LE(off + 36),
    });
  }
  const symbols = Object.create(null);
  for (const sec of sections) {
    if (sec.sh_type !== 2) continue; // SHT_SYMTAB
    const strSec = sections[sec.sh_link];
    if (!strSec) continue;
    const entsize = sec.sh_entsize || 16;
    const count = Math.floor(sec.sh_size / entsize);
    for (let i = 0; i < count; i++) {
      const o = sec.sh_offset + i * entsize;
      if (o + 16 > buf.length) break;
      const st_name = buf.readUInt32LE(o);
      const st_value = buf.readUInt32LE(o + 4);
      const st_size = buf.readUInt32LE(o + 8);
      const st_info = buf[o + 12];
      const st_type = st_info & 0x0f;
      if (st_name === 0 || st_value === 0) continue;
      if (st_type !== 1 && st_type !== 0) continue; // STT_OBJECT or STT_NOTYPE
      const nameStart = strSec.sh_offset + st_name;
      let nameEnd = nameStart;
      while (nameEnd < buf.length && buf[nameEnd] !== 0) nameEnd++;
      const name = buf.toString('utf8', nameStart, nameEnd);
      if (name && (!symbols[name] || st_type === 1)) {
        symbols[name] = { addr: st_value >>> 0, size: st_size >>> 0 };
      }
    }
  }
  return symbols;
}

function findCandidateElfs(rootDir) {
  const found = [];
  const skipDirs = new Set(['.git', 'Drivers', 'Middlewares', 'DSP', 'Document', 'Picture', 'tools', 'node_modules']);
  function walk(dir, depth) {
    if (depth > 5) return;
    let entries;
    try { entries = fs.readdirSync(dir, { withFileTypes: true }); } catch { return; }
    for (const ent of entries) {
      const full = path.join(dir, ent.name);
      if (ent.isDirectory()) {
        if (!skipDirs.has(ent.name)) walk(full, depth + 1);
      } else if (ent.isFile()) {
        const lower = ent.name.toLowerCase();
        const looksLikeElf = lower.endsWith('.elf') || lower.endsWith('.axf') || ent.name === 'RCS_H7';
        if (!looksLikeElf) continue;
        try {
          const st = fs.statSync(full);
          if (st.size < 4096) continue;
          const fd = fs.openSync(full, 'r');
          const hdr = Buffer.alloc(4);
          fs.readSync(fd, hdr, 0, 4, 0);
          fs.closeSync(fd);
          if (hdr[0] === 0x7f && hdr[1] === 0x45 && hdr[2] === 0x4c && hdr[3] === 0x46) {
            found.push({ path: full, mtimeMs: st.mtimeMs, size: st.size });
          }
        } catch {}
      }
    }
  }
  walk(rootDir, 0);
  found.sort((a, b) => b.mtimeMs - a.mtimeMs);
  return found;
}

// -------------------- OpenOCD TCL RPC Client --------------------
class OpenOcdClient {
  constructor() {
    this.socket = null;
    this.connected = false;
    this.host = DEFAULT_TCL_HOST;
    this.port = DEFAULT_TCL_PORT;
    this.rxBuf = '';
    this.queue = [];
    this.inFlight = null;
  }

  connect(host = this.host, port = this.port) {
    this.disconnect();
    this.host = host;
    this.port = Number(port);
    return new Promise((resolve, reject) => {
      const sock = new net.Socket();
      let settled = false;
      sock.setNoDelay(true);
      sock.setTimeout(3000);

      sock.once('connect', () => {
        sock.setTimeout(0);
        this.socket = sock;
        this.connected = true;
        this.rxBuf = '';
        if (!settled) { settled = true; resolve(); }
      });

      sock.on('data', (chunk) => {
        this.rxBuf += chunk.toString('utf8');
        let idx;
        while ((idx = this.rxBuf.indexOf('\x1a')) !== -1) {
          const resp = this.rxBuf.slice(0, idx);
          this.rxBuf = this.rxBuf.slice(idx + 1);
          if (this.inFlight) {
            const cur = this.inFlight;
            clearTimeout(cur.timer);
            this.inFlight = null;
            cur.resolve(resp.trim());
            this._pump();
          }
        }
      });

      sock.on('timeout', () => {
        sock.destroy(new Error('OpenOCD connection timeout'));
      });

      sock.on('error', (err) => {
        if (!settled) { settled = true; reject(err); }
        this._failAll(err);
      });

      sock.on('close', () => {
        this.connected = false;
        this.socket = null;
        this._failAll(new Error('OpenOCD disconnected'));
      });

      sock.connect(this.port, this.host);
    });
  }

  disconnect() {
    if (this.socket) {
      try { this.socket.destroy(); } catch {}
      this.socket = null;
    }
    this.connected = false;
    this._failAll(new Error('Disconnected'));
  }

  _failAll(err) {
    if (this.inFlight) {
      clearTimeout(this.inFlight.timer);
      this.inFlight.reject(err);
      this.inFlight = null;
    }
    while (this.queue.length > 0) {
      this.queue.shift().reject(err);
    }
  }

  exec(cmd, timeoutMs = 1500) {
    if (!this.connected || !this.socket) {
      return Promise.reject(new Error('OpenOCD not connected'));
    }
    return new Promise((resolve, reject) => {
      this.queue.push({ cmd, timeoutMs, resolve, reject });
      this._pump();
    });
  }

  _pump() {
    if (this.inFlight || this.queue.length === 0 || !this.connected || !this.socket) return;
    const item = this.queue.shift();
    const timer = setTimeout(() => {
      if (this.inFlight === item) {
        this.inFlight = null;
        item.reject(new Error(`OpenOCD timeout: ${item.cmd}`));
        this.disconnect();
      }
    }, item.timeoutMs);
    item.timer = timer;
    this.inFlight = item;
    this.socket.write(item.cmd + '\x1a');
  }

  async readMemory(addr, width, count) {
    const hexAddr = '0x' + (addr >>> 0).toString(16);
    const raw = await this.exec(`read_memory ${hexAddr} ${width} ${count}`);
    if (!raw || /error|invalid|failed/i.test(raw)) {
      throw new Error(`read_memory failed (${hexAddr}): ${raw}`);
    }
    const parts = raw.trim().split(/\s+/);
    if (parts.length < count) {
      throw new Error(`read_memory short read (${parts.length}/${count}) at ${hexAddr}`);
    }
    return parts.slice(0, count).map(s => Number(s) >>> 0);
  }

  async writeMemory(addr, width, value) {
    const hexAddr = '0x' + (addr >>> 0).toString(16);
    const hexVal = '0x' + (value >>> 0).toString(16);
    const raw = await this.exec(`write_memory ${hexAddr} ${width} {${hexVal}}`);
    if (raw && /error|invalid|failed/i.test(raw)) {
      throw new Error(`write_memory failed (${hexAddr}): ${raw}`);
    }
  }
}

function u32ToF32(u32) {
  const b = Buffer.allocUnsafe(4);
  b.writeUInt32LE(u32 >>> 0, 0);
  return b.readFloatLE(0);
}

function f32ToU32(f32) {
  const b = Buffer.allocUnsafe(4);
  b.writeFloatLE(Number(f32), 0);
  return b.readUInt32LE(0);
}

function isValidRamPtr(addr) {
  return (addr >= 0x20000000 && addr < 0x20020000) || (addr >= 0x24000000 && addr < 0x24080000);
}

// -------------------- Application State --------------------
const ocd = new OpenOcdClient();
const sseClients = new Set();
const logs = [];

const state = {
  mockMode: process.argv.includes('--mock'),
  elfPath: null,
  elfMtimeMs: 0,
  symbols: {},
  missingSymbols: [],
  candidates: [],
  connected: false,
  tclHost: DEFAULT_TCL_HOST,
  tclPort: DEFAULT_TCL_PORT,
  yawMotorPtr: 0,
  pitchSmallMotorPtr: 0,
  sampleRateHz: 0,
  targetMs: 12,
  openocdProc: null,
  openocdRunning: false,
  params: {},
  status: {
    motorState: 0,
    motorLastErr: 0,
    motorTempMos: 0,
    motorTempRotor: 0,
    motorRxCount: 0,
    dr16State: 0,
    visionTracking: 0,
    visionRxCount: 0,
    bigPitchPosRad: 0,
    bigPitchDeployActive: 0,
    yawBootEncRad: null,
  },
};

// Initialize default mock values
const mockParams = {
  g_gimbal_dm_bench_enable: 1,
  g_gimbal_yaw_lock_enable: 1,
  g_gimbal_yaw_test_mode: 2,
  g_gimbal_yaw_target_deg: 0,
  g_gimbal_yaw_target_speed_deg_s: 0,
  g_gimbal_dm_clear_err: 0,
  yaw_native_kd: 2.5,
  yaw_spd_ki: 0.03,
  yaw_spd_ilim: 0.65,
  yaw_spd_lpf: 0.45,
  yaw_max_torque: 2.5,
  yaw_ang_kp: 8.0,
  yaw_ang_ki: 0.5,
  yaw_ang_ilim: 4.58,
  yaw_ang_deadband: 0.05,
  g_gimbal_yaw_settle_bleed_en: 1,
  g_gimbal_yaw_ff_enable: 1,
  gimbal_yaw_vel_ff_gain: 1.0,
  gimbal_yaw_acc_ff_gain: 0.02,
  g_gimbal_yaw_coulomb_ff_nm: 0.18,
  g_gimbal_yaw_fric_vel_th_ds: 8.0,
  g_gimbal_yaw_viscous_ff: 0.0,
  g_gimbal_yaw_ff_torque_nm: 0.0,
};

function addLog(msg) {
  const line = `[${new Date().toLocaleTimeString('zh-CN', { hour12: false })}] ${msg}`;
  logs.push(line);
  if (logs.length > 200) logs.shift();
  broadcastSSE('log', { line });
}

function broadcastSSE(event, payload) {
  if (sseClients.size === 0) return;
  const data = `event: ${event}\ndata: ${JSON.stringify(payload)}\n\n`;
  for (const res of sseClients) {
    try { res.write(data); } catch { sseClients.delete(res); }
  }
}

function loadElf(targetPath) {
  state.candidates = findCandidateElfs(PROJECT_ROOT);
  let chosen = targetPath;
  if (!chosen) {
    // Prefer the newest ELF that actually contains g_gimbal_yaw_dbg
    for (const c of state.candidates) {
      try {
        const syms = parseElf32Symbols(c.path);
        if (syms['g_gimbal_yaw_dbg'] && syms['yaw_dm_motor']) {
          chosen = c.path;
          break;
        }
      } catch {}
    }
    if (!chosen && state.candidates.length > 0) {
      chosen = state.candidates[0].path;
    }
  }
  if (!chosen || !fs.existsSync(chosen)) {
    state.elfPath = null;
    state.symbols = {};
    state.missingSymbols = [...REQUIRED_SYMBOLS];
    addLog('未找到包含 Yaw 调试符号的 ELF 文件，请先在 Visual Studio (VisualGDB) 中编译工程。');
    return false;
  }
  try {
    const st = fs.statSync(chosen);
    const syms = parseElf32Symbols(chosen);
    state.elfPath = chosen;
    state.elfMtimeMs = st.mtimeMs;
    state.symbols = syms;
    state.missingSymbols = REQUIRED_SYMBOLS.filter(s => !syms[s]);
    const foundCount = REQUIRED_SYMBOLS.length - state.missingSymbols.length;
    addLog(`已加载符号表: ${path.relative(PROJECT_ROOT, chosen)} (${foundCount}/${REQUIRED_SYMBOLS.length} 核心符号)`);
    if (state.missingSymbols.length > 0) {
      addLog(`缺少符号 (${state.missingSymbols.length}): ${state.missingSymbols.slice(0, 6).join(', ')}${state.missingSymbols.length > 6 ? '...' : ''}`);
    }
    return true;
  } catch (err) {
    addLog(`解析 ELF 失败: ${err.message}`);
    return false;
  }
}

function checkElfReload() {
  if (!state.elfPath) {
    const cands = findCandidateElfs(PROJECT_ROOT);
    if (cands.length !== state.candidates.length) loadElf();
    return;
  }
  try {
    const st = fs.statSync(state.elfPath);
    if (st.mtimeMs !== state.elfMtimeMs) {
      loadElf(state.elfPath);
    }
  } catch {}
}

function resolveParamAddress(def) {
  if (def.symbol) {
    const s = state.symbols[def.symbol];
    return s ? s.addr : 0;
  }
  if (def.ptr === 'yaw_dm_motor') {
    if (!isValidRamPtr(state.yawMotorPtr)) return 0;
    return (state.yawMotorPtr + def.offset) >>> 0;
  }
  if (def.ptr === 'pitch_small_dm_motor') {
    if (!isValidRamPtr(state.pitchSmallMotorPtr)) return 0;
    return (state.pitchSmallMotorPtr + def.offset) >>> 0;
  }
  return 0;
}

async function readAllParamsAndStatus() {
  if (state.mockMode) {
    state.params = { ...mockParams };
    state.status = {
      motorState: 1,
      motorLastErr: 0,
      motorTempMos: 34,
      motorTempRotor: 36,
      motorRxCount: Math.floor(Date.now() / 10) % 100000,
      dr16State: 0,
      visionTracking: 0,
      visionRxCount: 0,
      bigPitchPosRad: 0,
      bigPitchDeployActive: 0,
      yawBootEncRad: 0,
    };
    return;
  }
  if (!ocd.connected) return;

  // 1. Dereference yaw_dm_motor pointer
  if (state.symbols.yaw_dm_motor) {
    const [ptr] = await ocd.readMemory(state.symbols.yaw_dm_motor.addr, 32, 1);
    state.yawMotorPtr = isValidRamPtr(ptr) ? ptr : 0;
  }

  // 1b. Dereference pitch_small_dm_motor pointer
  if (state.symbols.pitch_small_dm_motor) {
    const [ptr] = await ocd.readMemory(state.symbols.pitch_small_dm_motor.addr, 32, 1);
    state.pitchSmallMotorPtr = isValidRamPtr(ptr) ? ptr : 0;
  }

  // 2. Read motor Data telemetry if pointer valid
  if (isValidRamPtr(state.yawMotorPtr)) {
    const words = await ocd.readMemory(state.yawMotorPtr + 32, 32, 10);
    const w0 = words[0]; // offset 32..35: Initlized, Motor_ID, State, LastErrorState
    state.status.motorState = (w0 >>> 16) & 0xff;
    state.status.motorLastErr = (w0 >>> 24) & 0xff;
    state.status.motorTempMos = u32ToF32(words[6]);   // +56
    state.status.motorTempRotor = u32ToF32(words[7]); // +60
    state.status.motorRxCount = words[9];             // +68
  }

  // 3. Read DR16 & vision status
  if (state.symbols.g_dr16_ctrl_state) {
    const [v] = await ocd.readMemory(state.symbols.g_dr16_ctrl_state.addr, 8, 1);
    state.status.dr16State = v;
  }
  if (state.symbols.g_dr16_vision_tracking) {
    const [v] = await ocd.readMemory(state.symbols.g_dr16_vision_tracking.addr, 8, 1);
    state.status.visionTracking = v;
  }
  if (state.symbols.vision_rx_count) {
    const [v] = await ocd.readMemory(state.symbols.vision_rx_count.addr, 32, 1);
    state.status.visionRxCount = v;
  }

  // 3b. Read g_gimbal_big_pitch_dbg: motor_pos_rad (offset 0, f32) + deploy_active (offset 28, u8)
  // struct layout: motor_pos_rad[0] vel[4] torque[8] cmd_pos[12] cmd_kp[16] cmd_kd[20] cmd_torque[24] deploy_active[28] holding_stop[29]
  if (state.symbols.g_gimbal_big_pitch_dbg) {
    const base = state.symbols.g_gimbal_big_pitch_dbg.addr;
    const [posW] = await ocd.readMemory(base, 32, 1);
    const posVal = u32ToF32(posW);
    if (Number.isFinite(posVal)) state.status.bigPitchPosRad = posVal;
    const [flags] = await ocd.readMemory(base + 28, 8, 1);
    state.status.bigPitchDeployActive = flags & 0x01;
  }

  // 3c. Read g_dr16_yaw_boot_enc_rad (f32, 上电初始 Yaw 编码器角，台架折叠归中基准)
  if (state.symbols.g_dr16_yaw_boot_enc_rad) {
    const [w] = await ocd.readMemory(state.symbols.g_dr16_yaw_boot_enc_rad.addr, 32, 1);
    const v = u32ToF32(w);
    state.status.yawBootEncRad = Number.isFinite(v) ? v : null;
  }

  // 4. Read tunable parameters
  const nextParams = { ...state.params };
  for (const def of PARAM_DEFS) {
    const addr = resolveParamAddress(def);
    if (!addr) continue;
    if (def.type === 'u8') {
      const [v] = await ocd.readMemory(addr, 8, 1);
      nextParams[def.key] = v;
    } else if (def.type === 'f32') {
      const [w] = await ocd.readMemory(addr, 32, 1);
      const val = u32ToF32(w);
      if (Number.isFinite(val)) nextParams[def.key] = Number(val.toFixed(5));
    }
  }
  state.params = nextParams;
}

async function writeParam(key, rawValue) {
  const def = PARAM_BY_KEY.get(key);
  if (!def) throw new Error(`Unknown param: ${key}`);
  let val = Number(rawValue);
  if (!Number.isFinite(val)) throw new Error('Invalid number');
  val = Math.min(def.max, Math.max(def.min, val));
  if (def.type === 'u8') val = Math.round(val);

  if (state.mockMode) {
    mockParams[key] = val;
    state.params[key] = val;
    addLog(`[MOCK] 写入 ${key} = ${val}`);
    return val;
  }
  if (!ocd.connected) throw new Error('OpenOCD 未连接');

  if (def.ptr === 'yaw_dm_motor' && !isValidRamPtr(state.yawMotorPtr) && state.symbols.yaw_dm_motor) {
    const [ptr] = await ocd.readMemory(state.symbols.yaw_dm_motor.addr, 32, 1);
    state.yawMotorPtr = isValidRamPtr(ptr) ? ptr : 0;
  }
  if (def.ptr === 'pitch_small_dm_motor' && !isValidRamPtr(state.pitchSmallMotorPtr) && state.symbols.pitch_small_dm_motor) {
    const [ptr] = await ocd.readMemory(state.symbols.pitch_small_dm_motor.addr, 32, 1);
    state.pitchSmallMotorPtr = isValidRamPtr(ptr) ? ptr : 0;
  }
  const addr = resolveParamAddress(def);
  if (!addr) throw new Error(`符号地址未解析: ${key}`);

  if (def.type === 'u8') {
    await ocd.writeMemory(addr, 8, val);
  } else if (def.type === 'f32') {
    await ocd.writeMemory(addr, 32, f32ToU32(val));
  }
  state.params[key] = val;
  addLog(`写入 ${key} = ${val} (0x${addr.toString(16)})`);
  return val;
}

async function readYawDebugSample() {
  if (state.mockMode) {
    const t = Date.now() * 0.001;
    const mode = mockParams.g_gimbal_yaw_test_mode;
    let target = mockParams.g_gimbal_yaw_target_deg;
    let velRef = 0;
    if (mode === 2) {
      target = 30 * Math.sin(2 * Math.PI * 0.5 * t);
      velRef = 30 * 2 * Math.PI * 0.5 * Math.cos(2 * Math.PI * 0.5 * t);
    } else if (mode === 1) {
      velRef = mockParams.g_gimbal_yaw_target_speed_deg_s;
    }
    const lag = Math.max(0.02, 0.25 - 0.18 * mockParams.gimbal_yaw_vel_ff_gain);
    const measure = mode === 2 ? 30 * Math.sin(2 * Math.PI * 0.5 * (t - lag)) : target * 0.98;
    const gyro = velRef * 0.97 + (Math.random() - 0.5) * 2.0;
    return {
      t: Date.now(),
      target_deg: target,
      measure_deg: measure,
      err_deg: target - measure,
      gyro_deg_s: gyro,
      speed_ref_deg_s: velRef,
      speed_filtered_deg_s: gyro,
      speed_err_deg_s: velRef - gyro,
      angle_pid_out_deg_s: (target - measure) * mockParams.yaw_ang_kp,
      speed_pid_out_nm: 0.08 * Math.sin(t),
      motor_pos_rad: measure * Math.PI / 180,
      motor_vel_rad_s: gyro * Math.PI / 180,
      cmd_vel_rad_s: velRef * Math.PI / 180,
      cmd_kd: mockParams.yaw_native_kd,
      cmd_torque_nm: 0.45 * Math.cos(2 * Math.PI * 0.5 * t),
      vel_ff_deg_s: velRef * mockParams.gimbal_yaw_vel_ff_gain,
      acc_ff_nm: -0.2 * Math.sin(2 * Math.PI * 0.5 * t),
      fric_ff_nm: mockParams.g_gimbal_yaw_coulomb_ff_nm * Math.tanh(velRef / Math.max(1, mockParams.g_gimbal_yaw_fric_vel_th_ds)),
      total_ff_nm: 0.3 * Math.cos(2 * Math.PI * 0.5 * t),
      test_mode_active: mode,
      lock_active: mockParams.g_gimbal_yaw_lock_enable,
      speed_only_active: mode === 1 ? 1 : 0,
      imu_fresh: 1,
    };
  }
  if (!ocd.connected || !state.symbols.g_gimbal_yaw_dbg) return null;
  const w = await ocd.readMemory(state.symbols.g_gimbal_yaw_dbg.addr, 32, YAW_DBG_SIZE_WORDS);
  const flags = w[17];
  return {
    t: Date.now(),
    target_deg: u32ToF32(w[0]),
    measure_deg: u32ToF32(w[1]),
    err_deg: u32ToF32(w[2]),
    gyro_deg_s: u32ToF32(w[3]),
    speed_ref_deg_s: u32ToF32(w[4]),
    speed_filtered_deg_s: u32ToF32(w[5]),
    speed_err_deg_s: u32ToF32(w[4]) - u32ToF32(w[5]),
    angle_pid_out_deg_s: u32ToF32(w[6]),
    speed_pid_out_nm: u32ToF32(w[7]),
    motor_pos_rad: u32ToF32(w[8]),
    motor_vel_rad_s: u32ToF32(w[9]),
    cmd_vel_rad_s: u32ToF32(w[10]),
    cmd_kd: u32ToF32(w[11]),
    cmd_torque_nm: u32ToF32(w[12]),
    vel_ff_deg_s: u32ToF32(w[13]),
    acc_ff_nm: u32ToF32(w[14]),
    fric_ff_nm: u32ToF32(w[15]),
    total_ff_nm: u32ToF32(w[16]),
    test_mode_active: flags & 0xff,
    lock_active: (flags >>> 8) & 0xff,
    speed_only_active: (flags >>> 16) & 0xff,
    imu_fresh: (flags >>> 24) & 0xff,
  };
}

// -------------------- Pitch Debug Sample --------------------
// Gimbal_PitchLock_Debug_t layout: 18×f32 + 6×u8 (packed into 2 words at end)
// w[0]target_deg w[1]measure_deg w[2]err_deg w[3]gyro_deg_s
// w[4]speed_ref_deg_s w[5]speed_filtered_deg_s w[6]angle_pid_out_deg_s
// w[7]speed_pid_out_nm w[8]gravity_ff_nm w[9]motor_pos_rad
// w[10]motor_vel_rad_s w[11]cmd_vel_rad_s w[12]cmd_kd w[13]cmd_torque_nm
// w[14]vel_ff_deg_s w[15]acc_ff_nm w[16]fric_ff_nm w[17]total_ff_nm
// w[18]= {test_mode[7:0], lock_active[15:8], speed_only[23:16], imu_fresh[31:24]}
const PITCH_DBG_SIZE_WORDS = 19;

async function readPitchDebugSample() {
  if (state.mockMode) {
    const t = Date.now() * 0.001;
    const target = -5 * Math.sin(2 * Math.PI * 0.5 * t);
    const measure = -5 * Math.sin(2 * Math.PI * 0.5 * (t - 0.1));
    const velRef = -5 * 2 * Math.PI * 0.5 * Math.cos(2 * Math.PI * 0.5 * t);
    const gyro = velRef * 0.95 + (Math.random() - 0.5) * 1.0;
    return {
      p_target_deg: target, p_measure_deg: measure, p_err_deg: target - measure,
      p_gyro_deg_s: gyro, p_speed_ref_deg_s: velRef, p_speed_filt_deg_s: gyro,
      p_speed_err_deg_s: velRef - gyro,
      p_grav_ff_nm: 0.3 * Math.cos(measure * Math.PI / 180),
      p_cmd_torque_nm: 0.2 * Math.sin(t), p_speed_pid_nm: 0.1 * Math.sin(t),
      p_vel_ff_deg_s: velRef * 0.8, p_lock_active: 1, p_imu_fresh: 1,
    };
  }
  if (!ocd.connected || !state.symbols.g_gimbal_pitch_dbg) return null;
  const w = await ocd.readMemory(state.symbols.g_gimbal_pitch_dbg.addr, 32, PITCH_DBG_SIZE_WORDS);
  const flags = w[18];
  return {
    p_target_deg:       u32ToF32(w[0]),
    p_measure_deg:      u32ToF32(w[1]),
    p_err_deg:          u32ToF32(w[2]),
    p_gyro_deg_s:       u32ToF32(w[3]),
    p_speed_ref_deg_s:  u32ToF32(w[4]),
    p_speed_filt_deg_s: u32ToF32(w[5]),
    p_speed_err_deg_s:  u32ToF32(w[4]) - u32ToF32(w[5]),
    p_angle_pid_nm:     u32ToF32(w[6]),
    p_speed_pid_nm:     u32ToF32(w[7]),
    p_grav_ff_nm:       u32ToF32(w[8]),
    p_motor_pos_rad:    u32ToF32(w[9]),
    p_cmd_torque_nm:    u32ToF32(w[13]),
    p_vel_ff_deg_s:     u32ToF32(w[14]),
    p_acc_ff_nm:        u32ToF32(w[15]),
    p_lock_active:      (flags >>> 8) & 0xff,
    p_imu_fresh:        (flags >>> 24) & 0xff,
  };
}

// -------------------- VisualGDB OpenOCD Launcher --------------------
function findVisualGdbOpenOcd() {
  const localAppData = process.env.LOCALAPPDATA || '';
  const base = path.join(localAppData, 'VisualGDB', 'EmbeddedDebugPackages', 'com.sysprogs.arm.openocd');
  const exe = path.join(base, 'bin', 'openocd.exe');
  const scripts = path.join(base, 'share', 'openocd', 'scripts');
  if (fs.existsSync(exe)) return { exe, scripts };
  return null;
}

function startLocalOpenOcd(speedKhz = 1000, tclPort = DEFAULT_TCL_PORT) {
  if (state.openocdProc) {
    addLog('本地 OpenOCD 已在运行中。');
    return true;
  }
  const info = findVisualGdbOpenOcd();
  if (!info) {
    throw new Error('未找到 VisualGDB 自带的 openocd.exe，请手动启动 OpenOCD 后点击连接。');
  }
  const args = [
    '-s', info.scripts,
    '-f', 'interface/cmsis-dap.cfg',
    '-c', `adapter speed ${Number(speedKhz) || 1000}`,
    '-f', 'target/stm32h7x.cfg',
    '-c', 'reset_config none separate',
    '-c', `tcl_port ${Number(tclPort) || 6666}`,
    '-c', 'gdb_port 3333',
    '-c', 'telnet_port 4444',
    '-c', 'init',
  ];
  addLog(`启动 OpenOCD: ${info.exe} (SWD ${speedKhz} kHz, TCL ${tclPort})`);
  const proc = spawn(info.exe, args, { windowsHide: true });
  state.openocdProc = proc;
  state.openocdRunning = true;

  const onOut = (buf) => {
    const text = buf.toString('utf8').trim();
    if (!text) return;
    for (const ln of text.split(/\r?\n/)) {
      if (ln.trim()) addLog(`[OpenOCD] ${ln.trim()}`);
    }
  };
  proc.stdout.on('data', onOut);
  proc.stderr.on('data', onOut);
  proc.on('exit', (code) => {
    addLog(`OpenOCD 已退出 (code=${code})`);
    state.openocdProc = null;
    state.openocdRunning = false;
    if (ocd.connected) ocd.disconnect();
    broadcastState();
  });
  broadcastState();
  return true;
}

function stopLocalOpenOcd() {
  if (ocd.connected) ocd.disconnect();
  if (state.openocdProc) {
    try { state.openocdProc.kill(); } catch {}
    state.openocdProc = null;
    state.openocdRunning = false;
    addLog('已停止本地 OpenOCD。');
  }
  broadcastState();
}

function getPublicState() {
  return {
    connected: state.mockMode ? true : ocd.connected,
    mockMode: state.mockMode,
    openocdRunning: state.openocdRunning,
    tclHost: state.tclHost,
    tclPort: state.tclPort,
    elfPath: state.elfPath,
    elfRelPath: state.elfPath ? path.relative(PROJECT_ROOT, state.elfPath) : '',
    candidates: state.candidates.map(c => ({
      path: c.path,
      relPath: path.relative(PROJECT_ROOT, c.path),
      mtimeMs: c.mtimeMs,
      size: c.size,
    })),
    missingSymbols: state.missingSymbols,
    yawMotorPtr: state.yawMotorPtr ? ('0x' + state.yawMotorPtr.toString(16)) : '0x0',
    pitchSmallMotorPtr: state.pitchSmallMotorPtr ? ('0x' + state.pitchSmallMotorPtr.toString(16)) : '0x0',
    sampleRateHz: state.sampleRateHz,
    targetMs: state.targetMs,
    params: state.params,
    status: state.status,
    paramDefs: PARAM_DEFS,
  };
}

function broadcastState() {
  broadcastSSE('state', getPublicState());
}

// -------------------- Polling Loop --------------------
let sampleCountWindow = 0;
let lastRateTs = Date.now();
let tickIndex = 0;

async function pollLoop() {
  while (true) {
    const t0 = Date.now();
    try {
      if (state.mockMode || ocd.connected) {
        const sample = await readYawDebugSample();
        const pitchSample = await readPitchDebugSample();
        if (sample) {
          if (pitchSample) Object.assign(sample, pitchSample);
          broadcastSSE('sample', sample);
          sampleCountWindow++;
        }
        tickIndex++;
        if (tickIndex % 15 === 1) {
          checkElfReload();
          await readAllParamsAndStatus();
          broadcastState();
        }
      } else if (tickIndex % 20 === 0) {
        checkElfReload();
        tickIndex++;
      } else {
        tickIndex++;
      }
    } catch (err) {
      addLog(`轮询异常: ${err.message}`);
      if (ocd.connected) ocd.disconnect();
      broadcastState();
      await new Promise(r => setTimeout(r, 500));
    }

    const now = Date.now();
    if (now - lastRateTs >= 1000) {
      state.sampleRateHz = Math.round((sampleCountWindow * 1000) / (now - lastRateTs));
      sampleCountWindow = 0;
      lastRateTs = now;
    }
    const elapsed = Date.now() - t0;
    const targetMs = state.targetMs || (state.mockMode ? 20 : 12);
    await new Promise(r => setTimeout(r, Math.max(2, targetMs - elapsed)));
  }
}

// -------------------- HTTP Server --------------------
function readJsonBody(req) {
  return new Promise((resolve, reject) => {
    let body = '';
    req.on('data', c => { body += c; if (body.length > 65536) req.destroy(); });
    req.on('end', () => {
      try { resolve(body ? JSON.parse(body) : {}); } catch (e) { reject(e); }
    });
    req.on('error', reject);
  });
}

function sendJson(res, code, obj) {
  res.writeHead(code, { 'Content-Type': 'application/json; charset=utf-8' });
  res.end(JSON.stringify(obj));
}

const server = http.createServer(async (req, res) => {
  const url = new URL(req.url, `http://${req.headers.host}`);
  try {
    if (req.method === 'GET' && (url.pathname === '/' || url.pathname === '/index.html')) {
      const html = fs.readFileSync(path.join(__dirname, 'index.html'));
      res.writeHead(200, { 'Content-Type': 'text/html; charset=utf-8' });
      res.end(html);
      return;
    }

    if (req.method === 'GET' && url.pathname === '/api/state') {
      sendJson(res, 200, { ...getPublicState(), logs });
      return;
    }

    if (req.method === 'GET' && url.pathname === '/api/stream') {
      res.writeHead(200, {
        'Content-Type': 'text/event-stream',
        'Cache-Control': 'no-cache',
        'Connection': 'keep-alive',
      });
      res.write(`event: state\ndata: ${JSON.stringify(getPublicState())}\n\n`);
      sseClients.add(res);
      req.on('close', () => sseClients.delete(res));
      return;
    }

    if (req.method === 'POST' && url.pathname === '/api/connect') {
      const body = await readJsonBody(req);
      state.mockMode = Boolean(body.mockMode);
      if (state.mockMode) {
        ocd.disconnect();
        addLog('已切换到演示模式 (Mock)。');
        await readAllParamsAndStatus();
        broadcastState();
        sendJson(res, 200, { ok: true, state: getPublicState() });
        return;
      }
      const host = body.host || DEFAULT_TCL_HOST;
      const port = Number(body.port || DEFAULT_TCL_PORT);
      state.tclHost = host;
      state.tclPort = port;
      if (body.elfPath) loadElf(body.elfPath);
      await ocd.connect(host, port);
      addLog(`已连接 OpenOCD TCL RPC (${host}:${port})`);
      await readAllParamsAndStatus();
      broadcastState();
      sendJson(res, 200, { ok: true, state: getPublicState() });
      return;
    }

    if (req.method === 'POST' && url.pathname === '/api/disconnect') {
      state.mockMode = false;
      ocd.disconnect();
      addLog('已断开 OpenOCD 连接。');
      broadcastState();
      sendJson(res, 200, { ok: true });
      return;
    }

    if (req.method === 'POST' && url.pathname === '/api/openocd/start') {
      const body = await readJsonBody(req);
      const speed = Number(body.speedKhz || 1000);
      const port = Number(body.port || DEFAULT_TCL_PORT);
      startLocalOpenOcd(speed, port);
      sendJson(res, 200, { ok: true });
      return;
    }

    if (req.method === 'POST' && url.pathname === '/api/openocd/stop') {
      stopLocalOpenOcd();
      sendJson(res, 200, { ok: true });
      return;
    }

    if (req.method === 'POST' && url.pathname === '/api/elf') {
      const body = await readJsonBody(req);
      const ok = loadElf(body.elfPath || null);
      broadcastState();
      sendJson(res, 200, { ok, state: getPublicState() });
      return;
    }

    if (req.method === 'POST' && url.pathname === '/api/write') {
      const body = await readJsonBody(req);
      const applied = await writeParam(body.key, body.value);
      broadcastState();
      sendJson(res, 200, { ok: true, key: body.key, value: applied });
      return;
    }

    if (req.method === 'POST' && url.pathname === '/api/estop') {
      await writeParam('g_gimbal_yaw_target_speed_deg_s', 0).catch(() => {});
      await writeParam('g_gimbal_yaw_lock_enable', 0).catch(() => {});
      await writeParam('g_gimbal_dm_bench_enable', 0).catch(() => {});
      await writeParam('g_gimbal_yaw_test_mode', 0).catch(() => {});
      addLog('!!! 已触发上位机急停：Bench=0, YawLock=0, TestMode=0, TargetSpeed=0');
      broadcastState();
      sendJson(res, 200, { ok: true });
      return;
    }

    if (req.method === 'POST' && url.pathname === '/api/refresh') {
      await readAllParamsAndStatus();
      broadcastState();
      sendJson(res, 200, { ok: true, state: getPublicState() });
      return;
    }

    if (req.method === 'POST' && url.pathname === '/api/sample_rate') {
      const body = await readJsonBody(req);
      const ms = Number(body.ms);
      if (ms >= 5 && ms <= 100) {
        state.targetMs = ms;
        addLog(`采样间隔设为 ${ms} ms (~${Math.round(1000 / ms)} Hz)`);
      }
      sendJson(res, 200, { ok: true, targetMs: state.targetMs });
      return;
    }

    sendJson(res, 404, { error: 'Not found' });
  } catch (err) {
    sendJson(res, 500, { ok: false, error: err.message });
  }
});

loadElf();
server.listen(HTTP_PORT, '127.0.0.1', () => {
  console.log(`Yaw Tuner running at http://127.0.0.1:${HTTP_PORT}`);
  addLog(`服务已启动: http://127.0.0.1:${HTTP_PORT}`);
  pollLoop();
});

process.on('SIGINT', () => { stopLocalOpenOcd(); process.exit(0); });
process.on('SIGTERM', () => { stopLocalOpenOcd(); process.exit(0); });
