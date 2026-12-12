// Read-only explanation of one /api/control/state snapshot. Never use this to grant motion.
// REFERENCE, LIMITS and thresholds mirror v67_control/guard.py for the 14.5 cm supported stand.
(() => {
  'use strict';
  const reference = [-.06809, -.01890, .38280, -.11035, .04399, -.58175,
    -.03355, -.56480, .47879, .01183, .37548, -.52166];
  const leg = ['右前','左前','右后','左后'], joint = ['髋','大腿','小腿'];
  const axis = i => leg[Math.floor(i / 3)] + joint[i % 3];
  const limit = i => {
    const l = Math.floor(i / 3);
    if (i % 3 === 0) return [-1.05, 1.05];
    if (i % 3 === 1) return l === 0 || l === 3 ? [-3.1416, 1.5708] : [-1.5708, 3.1416];
    return l === 0 || l === 2 ? [.4, 2.1] : [-2.1, -.4];
  };
  const headings = ['控制器待机','驱动通信看门狗读回','12 台驱动失能回报','驱动故障码','关节模型限位',
    '14.5 cm 支撑起身姿态','关节静止速度','机身倾角','实机验收依据','板端实时状态连续 0.5 秒','本次启动许可'];
  const vec = (v,n) => Array.isArray(v) && v.length === n;
  const num = Number.isFinite, deg = x => x * 180 / Math.PI;
  const signed = x => (x > 0 ? '+' : '') + x.toFixed(1) + '°';
  const ageOK = x => num(x) && x >= 0 && x <= 100;
  const duration = x => (Math.floor(x*1000)/1000).toFixed(3)+' 秒';
  function liveWindow(w) {
    if (!w || typeof w!=='object') return ['unknown','此版本未单独返回实时计时结果。'];
    const reason=typeof w.reason==='string' ? w.reason.trim().slice(0,160) : '';
    const valid=num(w.elapsed_s) && w.elapsed_s>=0 && w.required_s===.5;
    if (valid && w.state==='passed' && w.passed===true && w.elapsed_s>=w.required_s)
      return ['pass','本次板端连续采样已达 '+duration(w.elapsed_s)+'，要求 0.500 秒。'];
    if (valid && w.state==='timing' && w.passed===false && w.elapsed_s<w.required_s)
      return ['pending','正在计时，已累计 '+duration(w.elapsed_s)+'，要求 0.500 秒。','计时中'];
    if (valid && w.state==='blocked' && w.passed===false && w.elapsed_s<w.required_s)
      return ['fail',(reason || '本次实时状态未满足连续采样条件。')+'（已累计 '+duration(w.elapsed_s)+'）'];
    return ['unknown',w.state==='unknown' && reason ? reason : '板端未返回一致、可用的实时计时结果。'];
  }
  // Only rewrites the operator-facing reasons list, never snapshot fields or the motion decision.
  function preflightReasonText(s) {
    const raw=Array.isArray(s?.reasons) ? s.reasons.filter(x=>typeof x==='string'&&x.trim()) : [];
    if (s?.commissioned!==false || liveWindow(s.live_preflight)[0]==='unknown') return raw;
    const wait='等待连续0.5秒启动预检', missing='板端缺少标定或实机验收记录，关节方向、外置 IMU 安装方向、急停及通信超时尚未核准';
    const archive='完整启动许可需先归档与当前标定匹配的实机验收记录。';
    // If a record was rejected, retain its actual validation error in full.
    const hasEvidenceError=raw.some(x=>x.includes('验收记录')||x.includes('验证记录'));
    return [...new Set(raw.flatMap(x=>x===missing ? [archive]
      : x===wait ? (hasEvidenceError ? [] : [archive]) : [x]))];
  }
  function commissionDetail(s) {
    if (s?.commissioned!==true) return '';
    if (s.commission_source==='site_attestation')
      return '本次台架测试采用现场确认。操作者确认同事已完成相关测试，现场保护已就位。';
    if (s.commission_source==='measured_record')
      return '板端已接受与当前标定匹配的实机测量记录。';
    return '板端已接受当前标定的验收依据，快照未注明来源。';
  }
  function buildPreflight(s, elapsedMs) {
    if (!s || typeof s !== 'object' || typeof s.state !== 'string' || !num(elapsedMs) || elapsedMs < 0 || elapsedMs >= 1000) {
      return headings.map(name => ({name,status:'unknown',detail:'未取得有效的板端快照，请重新检查。'}));
    }
    const t = s.telemetry || {}, rows = [], put = (status,detail,badge) => rows.push({name:headings[rows.length],status,detail,badge});
    const reasons = Array.isArray(s.reasons) ? s.reasons.filter(v => typeof v === 'string') : [];
    const has = re => reasons.some(v => re.test(v));
    const states = ['IDLE','TRIPPED','ARMING','RISING','HOLDING'];
    if (!states.includes(s.state) || typeof s.active !== 'boolean') put('unknown','控制器状态未知。');
    else if (s.state === 'IDLE' && !s.active && !s.stop_pending) put('pass','板端处于待机。');
    else put('fail',s.state === 'TRIPPED' ? '失能锁定尚未解除。' + (s.trip_reason || '') : '控制器当前不具备从待机启动的条件。');

    const wt = t.drive_timeout_ticks;
    if (has(/未确认有效电机通信超时|通信看门狗读回为 0/)) put('fail','板端未确认全部驱动的通信超时设置。');
    else if (!vec(wt,12) || !wt.every(v => Number.isInteger(v) && v >= 0)) put('unknown','未获得 12 台驱动的超时参数。');
    else if (wt.some(v => v < 100 || v > 2000)) put('fail','超出 5–100 ms 配置范围的驱动有 ' + wt.map((v,i) => v < 100 || v > 2000 ? axis(i) : '').filter(Boolean).join('、') + '。');
    else put('pass', '12 台均已读回' + (Math.min(...wt) === Math.max(...wt) ? ' ' + wt[0]/20 : ' ' + Math.min(...wt)/20 + '–' + Math.max(...wt)/20) + ' ms。此数值为驱动的超时设置。');

    const en = t.enabled, faults = t.faults;
    const noFresh = has(/尚无全部 12 台驱动的新鲜使能状态回报|驱动的运行状态|status_stamp/);
    if (vec(en,12) && en.some(v => v === true)) put('fail','检测到驱动报告已使能。');
    else if (!vec(en,12) || !en.every(v => v === false) || noFresh) put('unknown','未确认 12 台驱动均有有效的失能回报。');
    else if (s.state === 'IDLE' || s.disable_confirmed === true || s.ready === true)
      put('pass','板端采样时 12 台均报告失能。');
    else put('unknown','12 台均曾报告失能，当前快照未确认全部回报有效。');
    if (!vec(faults,12)) put('unknown','没有完整的逐台故障码。');
    else if (faults.some(v => Number.isInteger(v) && v > 0)) put('fail','有故障回报的关节为 ' + faults.map((v,i) => v > 0 ? axis(i) : '').filter(Boolean).join('、') + '。');
    else if (noFresh || !faults.every(v => v === 0) || !vec(en,12) || !en.every(v=>typeof v === 'boolean')) put('unknown','缺少有效的逐台故障回报。');
    else put('pass','快照内 12 台故障码均为 0。');

    // Evaluate source ages at board sampling time. Network travel time is not motor sample age.
    const q = t.q_rad, ages = t.joint_age_ms;
    const fresh = reference.map((_,i) => vec(q,12) && vec(ages,12) && num(q[i]) && ageOK(ages[i]));
    const missing = fresh.map((v,i) => v ? '' : axis(i)).filter(Boolean);
    const poseBad = [], rangeBad = [];
    fresh.forEach((ok,i) => {
      if (!ok) return;
      const [lo,hi] = limit(i), d = q[i]-reference[i];
      if (q[i]<lo || q[i]>hi) rangeBad.push(axis(i)+' '+signed(deg(q[i])));
      if (Math.abs(d)>8*Math.PI/180) poseBad.push(axis(i)+' '+signed(deg(d)));
    });
    const absent = missing.length ? '这些关节缺少 100 ms 内的角度读数，'+missing.join('、')+'。' : '';
    put(rangeBad.length ? 'fail' : missing.length ? 'unknown' : 'pass',
      (rangeBad.length ? '超出模型行程的估算角为 '+rangeBad.join('、')+'。' : missing.length ? '' : '12 个估算角均在各自模型限位内。') + absent);
    put(poseBad.length ? 'fail' : missing.length ? 'unknown' : 'pass',
      (poseBad.length ? '允许偏差 ±8°，超差关节为 '+poseBad.join('、')+'。' : missing.length ? '' : '12 个关节距参考角均在 ±8° 内。') + absent);

    const dq=t.dq_rad_s, fast=vec(dq,12) ? dq.map((v,i)=>num(v) && Math.abs(v)>.35 ? axis(i)+' '+v.toFixed(2)+' rad/s' : '').filter(Boolean) : [];
    if (fast.length) put('fail','启动关节速度上限为 0.35 rad/s，超过限值的关节为 '+fast.join('、')+'。');
    else if (!vec(dq,12) || !dq.every(num) || has(/joint_stamp|velocity_stamp/)) put('unknown','没有 12 个有效的关节速度读数。');
    else put('pass','快照内最大关节速度 '+Math.max(...dq.map(Math.abs)).toFixed(2)+' rad/s，启动上限 0.35 rad/s。');
    const g=t.gravity_body;
    if (!ageOK(t.imu_age_ms) || !vec(g,3) || !g.every(num)) put('unknown','外置 IMU 缺少 100 ms 内的有效重力方向。');
    else {
      const gn=Math.hypot(...g);
      if (!(gn>.97 && gn<1.03)) put('fail','重力向量长度超出板端有效范围。');
      else {
        const cosine=Math.min(1,Math.max(-1,-g[2]/gn)), tilt=deg(Math.acos(cosine));
        put(cosine >= Math.cos(8*Math.PI/180) ? 'pass' : 'fail','板端采样倾角 '+tilt.toFixed(1)+'°，起身上限 8°。');
      }
    }
    if (s.commissioned===true) put('pass',commissionDetail(s));
    else if (s.commissioned===false) put('pending','板端尚无与当前标定匹配且已获接受的完整记录。已做过的关节方向、IMU 安装、供电范围、急停与断联失能试验可沿用原始记录归档。');
    else put('unknown','快照未提供实机验收结果。');
    put(...liveWindow(s.live_preflight));
    if (s.ready===false) put('fail','板端当前未发放启动许可。请查看各项结果与板端的启动条件列表。','未许可');
    else if (s.ready===true && Array.isArray(s.reasons) && !s.reasons.length &&
        rows.every((r,i) => r.status==='pass' || i===rows.length-1 && s.live_preflight==null)) put('pass','板端已许可启动，仍需操作员点击启动。','已许可');
    else put('unknown','未取得一致的板端许可状态。');
    return rows;
  }
  if (typeof window !== 'undefined') Object.assign(window,{buildPreflight,preflightReasonText,commissionDetail});
  if (typeof module !== 'undefined' && module.exports) module.exports = {buildPreflight,preflightReasonText,commissionDetail};
})();
