/*
 * Minimal MAVLink v1/v2 codec covering the ArduPilot messages the field configurator uses.
 * Works in the browser (window.MAV) and in Node (require('./mavlink.js')).
 */
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.MAV = factory();
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  const MSG = {
    HEARTBEAT: 0, SYS_STATUS: 1, PARAM_REQUEST_READ: 20, PARAM_REQUEST_LIST: 21,
    PARAM_VALUE: 22, PARAM_SET: 23, GPS_RAW_INT: 24, REQUEST_DATA_STREAM: 66,
    COMMAND_LONG: 76, COMMAND_ACK: 77, MAG_CAL_PROGRESS: 191, MAG_CAL_REPORT: 192,
    STATUSTEXT: 253,
  };
  const CRC_EXTRA = { 0: 50, 1: 124, 20: 214, 21: 159, 22: 220, 23: 168, 24: 24, 66: 148,
    76: 152, 77: 143, 191: 92, 192: 36, 253: 83 };
  // Payload length without extension fields (v2 frames may be shorter: zero-truncated)
  const BASE_LEN = { 0: 9, 1: 31, 20: 20, 21: 2, 22: 25, 23: 23, 24: 30, 66: 6,
    76: 33, 77: 3, 191: 27, 192: 44, 253: 51 };
  // CRC seed for every ArduPilot (ardupilotmega dialect) message, so frames we don't decode
  // can still be verified and skipped safely. Generated from pymavlink.
  const CRC_ALL = Object.fromEntries('0:50,1:124,2:137,4:237,5:217,6:104,7:119,11:89,20:214,21:159,22:220,23:168,24:24,25:23,26:170,27:144,28:67,29:115,30:39,31:246,32:185,33:104,34:237,35:244,36:222,37:212,38:9,39:254,40:230,41:28,42:28,43:132,44:221,45:232,46:11,47:153,48:41,49:39,50:78,51:196,54:15,55:3,61:167,62:183,63:119,64:191,65:118,66:148,67:21,69:243,70:124,73:38,74:20,75:158,76:152,77:143,81:106,82:49,83:22,84:143,85:140,86:5,87:150,89:231,90:183,91:63,92:54,93:47,100:175,101:102,102:158,103:208,104:56,105:93,106:138,107:108,108:32,109:185,110:84,111:34,112:174,113:124,114:237,115:4,116:76,117:128,118:56,119:116,120:134,121:237,122:203,123:250,124:87,125:203,126:220,127:25,128:226,129:46,130:29,131:223,132:85,133:6,134:229,135:203,136:1,137:195,138:109,139:168,140:181,141:47,142:72,143:131,144:127,146:103,147:154,148:178,149:200,150:134,151:219,152:208,153:188,154:84,155:22,156:19,157:21,158:134,160:78,161:68,162:189,163:127,164:154,165:21,166:21,167:144,168:1,169:234,170:73,171:181,172:22,173:83,174:167,175:138,176:234,177:240,178:47,179:189,180:52,181:174,182:229,183:85,184:159,185:186,186:72,191:92,192:36,193:71,194:98,195:120,200:134,201:205,214:69,215:101,216:50,217:202,218:17,219:162,225:208,226:207,230:163,231:105,232:151,233:35,234:150,235:179,241:90,242:104,243:85,244:95,245:130,246:184,247:81,248:8,249:204,250:49,251:170,252:44,253:83,254:46,256:71,257:131,258:187,259:92,260:146,261:179,262:12,263:133,264:49,265:26,266:193,267:35,268:14,269:109,270:59,271:22,275:126,276:18,277:62,280:70,281:48,282:123,283:74,284:99,285:137,286:210,287:1,288:20,295:234,296:158,299:19,301:243,310:28,311:95,320:243,321:88,322:243,323:78,324:132,330:23,331:91,332:236,333:231,335:225,339:199,340:99,345:209,350:232,360:11,370:75,373:117,375:251,376:199,385:147,386:132,387:4,388:8,390:156,9000:113,9005:117,10001:209,10002:186,10003:4,10004:133,10005:103,10006:193,10007:71,10008:240,10151:195,11000:134,11001:15,11002:234,11003:64,11004:11,11005:93,11010:46,11011:106,11020:205,11030:144,11031:133,11032:85,11033:195,11034:79,11035:128,11036:177,11037:130,11038:47,11039:142,11040:132,11041:208,11042:201,11043:193,11044:189,11060:162,12900:114,12901:254,12902:140,12903:249,12904:77,12905:49,12915:94,12918:139,12919:7,12920:20,42000:227,42001:239,50001:246,50002:181,50003:62,50004:240,50005:152,52000:13,52001:239'.split(',').map((kv) => kv.split(':').map(Number)));

  function crcAcc(b, crc) {
    let t = (b ^ (crc & 0xff)) & 0xff;
    t = (t ^ (t << 4)) & 0xff;
    return ((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xffff;
  }
  function crcCalc(bytes, from, to, extra) {
    let c = 0xffff;
    for (let i = from; i < to; i++) c = crcAcc(bytes[i], c);
    return crcAcc(extra, c);
  }
  function toU8(x) {
    if (x instanceof Uint8Array) return x;
    if (ArrayBuffer.isView(x)) return new Uint8Array(x.buffer, x.byteOffset, x.byteLength);
    return new Uint8Array(x);
  }
  function readStr(dv, off, n) {
    let s = '';
    for (let i = 0; i < n; i++) {
      const c = dv.getUint8(off + i);
      if (c === 0) break;
      s += String.fromCharCode(c);
    }
    return s;
  }
  function writeStr(u8, off, n, s) {
    for (let i = 0; i < n && i < s.length; i++) u8[off + i] = s.charCodeAt(i) & 0xff;
  }

  function decode(id, dv) {
    const L = true;
    switch (id) {
      case 0: return { custom_mode: dv.getUint32(0, L), type: dv.getUint8(4), autopilot: dv.getUint8(5),
        base_mode: dv.getUint8(6), system_status: dv.getUint8(7) };
      case 1: return { load: dv.getUint16(12, L) / 10, voltage: dv.getUint16(14, L) / 1000,
        current: dv.getInt16(16, L) / 100, battery_remaining: dv.getInt8(30) };
      case 22: return { value: dv.getFloat32(0, L), count: dv.getUint16(4, L), index: dv.getUint16(6, L),
        id: readStr(dv, 8, 16), type: dv.getUint8(24) };
      case 24: return { lat: dv.getInt32(8, L) / 1e7, lon: dv.getInt32(12, L) / 1e7,
        fix_type: dv.getUint8(28), satellites: dv.getUint8(29) };
      case 76: {
        const p = [];
        for (let i = 0; i < 7; i++) p.push(dv.getFloat32(i * 4, L));
        return { params: p, command: dv.getUint16(28, L), target_system: dv.getUint8(30),
          target_component: dv.getUint8(31), confirmation: dv.getUint8(32) };
      }
      case 77: return { command: dv.getUint16(0, L), result: dv.getUint8(2) };
      case 191: return { compass_id: dv.getUint8(12), cal_mask: dv.getUint8(13), cal_status: dv.getUint8(14),
        attempt: dv.getUint8(15), completion_pct: dv.getUint8(16) };
      case 192: return { fitness: dv.getFloat32(0, L), ofs: [dv.getFloat32(4, L), dv.getFloat32(8, L), dv.getFloat32(12, L)],
        compass_id: dv.getUint8(40), cal_mask: dv.getUint8(41), cal_status: dv.getUint8(42), autosaved: dv.getUint8(43) };
      case 253: return { severity: dv.getUint8(0), text: readStr(dv, 1, 50) };
      default: return {};
    }
  }

  class Parser {
    constructor(onMessage) {
      this.onMessage = onMessage;
      this.buf = new Uint8Array(0);
      this.stats = { ok: 0, bad: 0, other: 0 };
    }
    push(chunk) {
      const c = toU8(chunk);
      const nb = new Uint8Array(this.buf.length + c.length);
      nb.set(this.buf);
      nb.set(c, this.buf.length);
      const b = nb;
      let i = 0;
      while (i < b.length) {
        const stx = b[i];
        if (stx !== 0xfd && stx !== 0xfe) { i++; continue; }
        let len, total, msgid, seq, sys, comp, pStart;
        if (stx === 0xfe) {
          if (b.length - i < 8) break;
          len = b[i + 1]; total = len + 8;
          if (b.length - i < total) break;
          seq = b[i + 2]; sys = b[i + 3]; comp = b[i + 4]; msgid = b[i + 5]; pStart = i + 6;
        } else {
          if (b.length - i < 12) break;
          len = b[i + 1];
          total = len + 12 + ((b[i + 2] & 1) ? 13 : 0);
          if (b.length - i < total) break;
          seq = b[i + 4]; sys = b[i + 5]; comp = b[i + 6];
          msgid = b[i + 7] | (b[i + 8] << 8) | (b[i + 9] << 16); pStart = i + 10;
        }
        const crcPos = pStart + len;
        const extra = CRC_ALL[msgid];
        if (extra === undefined) {
          // Unknown message id: only trust its length if another frame starts right after it.
          const nxt = b[i + total];
          if (i + total === b.length || nxt === 0xfd || nxt === 0xfe) { this.stats.other++; i += total; }
          else i++;
          continue;
        }
        const crc = b[crcPos] | (b[crcPos + 1] << 8);
        if (crcCalc(b, i + 1, crcPos, extra) !== crc) { this.stats.bad++; i++; continue; }
        if (CRC_EXTRA[msgid] === undefined) { this.stats.other++; i += total; continue; } // valid, not decoded
        const full = new Uint8Array(Math.max(len, BASE_LEN[msgid] || 0));
        full.set(b.subarray(pStart, pStart + len));
        const msg = decode(msgid, new DataView(full.buffer));
        msg._id = msgid; msg._sys = sys; msg._comp = comp; msg._seq = seq; msg._ver = stx === 0xfe ? 1 : 2;
        this.stats.ok++;
        i += total;
        try { this.onMessage(msg); } catch (e) { console.error(e); }
      }
      this.buf = b.slice(i);
    }
  }

  class Encoder {
    constructor(sys = 255, comp = 190) { this.sys = sys; this.comp = comp; this.seq = 0; }
    frame(id, payload) {
      const len = payload.length;
      const out = new Uint8Array(len + 12);
      out[0] = 0xfd; out[1] = len; out[2] = 0; out[3] = 0;
      out[4] = this.seq; this.seq = (this.seq + 1) & 0xff;
      out[5] = this.sys; out[6] = this.comp;
      out[7] = id & 0xff; out[8] = (id >> 8) & 0xff; out[9] = (id >> 16) & 0xff;
      out.set(payload, 10);
      const crc = crcCalc(out, 1, 10 + len, CRC_EXTRA[id]);
      out[10 + len] = crc & 0xff; out[11 + len] = crc >> 8;
      return out;
    }
    _pack(id, fill) {
      const p = new Uint8Array(BASE_LEN[id]);
      fill(new DataView(p.buffer), p);
      return this.frame(id, p);
    }
    heartbeat() {
      return this._pack(0, (dv) => {
        dv.setUint32(0, 0, true); dv.setUint8(4, 6 /* GCS */); dv.setUint8(5, 8 /* INVALID */);
        dv.setUint8(6, 0); dv.setUint8(7, 4 /* ACTIVE */); dv.setUint8(8, 3);
      });
    }
    paramRequestList(ts, tc) {
      return this._pack(21, (dv) => { dv.setUint8(0, ts); dv.setUint8(1, tc); });
    }
    paramRequestRead(ts, tc, name, index) {
      return this._pack(20, (dv, u8) => {
        dv.setInt16(0, index, true); dv.setUint8(2, ts); dv.setUint8(3, tc); writeStr(u8, 4, 16, name || '');
      });
    }
    paramSet(ts, tc, name, value, type) {
      return this._pack(23, (dv, u8) => {
        dv.setFloat32(0, value, true); dv.setUint8(4, ts); dv.setUint8(5, tc);
        writeStr(u8, 6, 16, name); dv.setUint8(22, type);
      });
    }
    commandLong(ts, tc, command, params, confirmation = 0) {
      return this._pack(76, (dv) => {
        for (let i = 0; i < 7; i++) dv.setFloat32(i * 4, (params && params[i]) || 0, true);
        dv.setUint16(28, command, true); dv.setUint8(30, ts); dv.setUint8(31, tc); dv.setUint8(32, confirmation);
      });
    }
    requestDataStream(ts, tc, streamId, rateHz, start) {
      return this._pack(66, (dv) => {
        dv.setUint16(0, rateHz, true); dv.setUint8(2, ts); dv.setUint8(3, tc);
        dv.setUint8(4, streamId); dv.setUint8(5, start ? 1 : 0);
      });
    }
  }

  return { MSG, CRC_EXTRA, Parser, Encoder, crcCalc };
});
