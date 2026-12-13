"""SITL 驗證報告的圖（繁體中文）：讀 sitl_vo_fc_20261213/<run>/sitl_log.csv -> fig1..fig4_zh.png"""
import csv, math, os
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
plt.rcParams['font.family'] = ['Microsoft JhengHei', 'sans-serif']
plt.rcParams['axes.unicode_minus'] = False

RUNS = {'nav1': '第 1 版：平滑 VO 速度外推（5 m/s）', 'nav2': '第 2 版：送飛控自己的速度（5 m/s）',
        'vo': '最終版 --fc-vel vo（1.5 m/s）', 'none': '對照 --fc-vel none + EK3_SRC1_VELXY 0（1.5 m/s）'}
f = lambda x: float(x) if x not in ('', None) else math.nan


def load(run):
    return [r for r in csv.DictReader(open(os.path.join(OUT, run, 'sitl_log.csv'))) if r['armed'] == '1']


def err(r, a, b='true'):
    return math.hypot(f(r[a + '_n']) - f(r[b + '_n']), f(r[a + '_e']) - f(r[b + '_e']))


D = {k: load(k) for k in RUNS}
C = {'true': 'black', 'ekf': 'tab:blue', 'gps2': 'tab:red', 'tg': 'tab:green'}

# fig1: tracks
fig, ax = plt.subplots(2, 2, figsize=(12, 10.5))
for a, (k, title) in zip(ax.flat, RUNS.items()):
    rr = [r for r in D[k] if r['phase'] in ('climb', 'denied', 'home')]
    a.plot([f(r['true_e']) for r in rr], [f(r['true_n']) for r in rr], '-', color=C['true'], lw=1.6, label='真實位置（SITL）')
    a.plot([f(r['ekf_e']) for r in rr], [f(r['ekf_n']) for r in rr], '-', color=C['ekf'], lw=1, label='飛控 EKF 位置')
    a.plot([f(r['gps2_e']) for r in rr], [f(r['gps2_n']) for r in rr], '.', color=C['gps2'], ms=1.5, label='GPS 2 = 送入的 VO')
    tg = [r for r in rr if r['target_n']]
    a.plot([f(r['target_e']) for r in tg], [f(r['target_n']) for r in tg], '-', color=C['tg'], lw=3, alpha=.35, label='目標航線')
    a.set_title(title, fontsize=11); a.set_aspect('equal', 'datalim'); a.grid(alpha=.3)
    a.set_xlabel('東 (m)'); a.set_ylabel('北 (m)')
ax[0, 0].legend(fontsize=8, loc='lower left')
fig.suptitle('圖 1　GPS 1 關閉、只靠 VO 飛 20261213A 航線（起飛、爬升、5 個航點、回起飛點）', fontsize=13)
fig.tight_layout(); fig.savefig(os.path.join(OUT, 'fig1_tracks_zh.png'), dpi=110); plt.close(fig)

# fig2: EKF - true vs time
fig, ax = plt.subplots(4, 1, figsize=(12, 11), sharex=False)
for a, (k, title) in zip(ax, RUNS.items()):
    rr = D[k]
    t = [f(r['t']) for r in rr]
    a.plot(t, [err(r, 'ekf') for r in rr], color=C['ekf'], lw=1.2, label='EKF − 真實')
    a.plot(t, [err(r, 'gps2') for r in rr], '.', color=C['gps2'], ms=1.5, label='GPS 2（VO）− 真實')
    gl = [f(r['t']) for r in rr if int(f(r['ekf_flags']) if r['ekf_flags'] else 0) & 32768]
    if gl:
        a.plot(gl, [0.3] * len(gl), '|', color='orange', ms=8, label='EKF 判定 GPS Glitch')
    ph0 = None
    for r in rr:
        if r['phase'] != ph0:
            ph0 = r['phase']; a.axvline(f(r['t']), color='gray', lw=.6)
            a.text(f(r['t']) + 1, 0.95, {'ground': '', 'climb': '爬升', 'denied': 'GPS1 關閉飛航線', 'home': '回起飛點',
                                         'fallback': 'VO 中斷 6 s', 'lost': 'GPS1+VO 全失'}.get(ph0, ph0),
                   transform=a.get_xaxis_transform(), va='top', fontsize=8, color='dimgray')
    a.set_ylim(0, 12 if k != 'nav1' else 40); a.grid(alpha=.3); a.set_title(title, fontsize=10.5, loc='left')
    a.set_ylabel('誤差 (m)')
ax[0].legend(fontsize=8, loc='upper right'); ax[-1].set_xlabel('SITL 時間 (s)')
fig.suptitle('圖 2　飛控 EKF 位置誤差隨時間（藍線）與送入的 VO 誤差（紅點）', fontsize=13)
fig.tight_layout(); fig.savefig(os.path.join(OUT, 'fig2_error_zh.png'), dpi=110); plt.close(fig)

# fig3: nav1 oscillation zoom
rr = [r for r in D['nav1'] if 55 <= f(r['t']) <= 82]
fig, ax = plt.subplots(2, 1, figsize=(12, 6), sharex=True)
for a, comp, nm in ((ax[0], 'n', '北'), (ax[1], 'e', '東')):
    t = [f(r['t']) for r in rr]
    a.plot(t, [f(r['true_' + comp]) for r in rr], color=C['true'], lw=1.6, label='真實')
    a.plot(t, [f(r['ekf_' + comp]) for r in rr], color=C['ekf'], lw=1.2, label='EKF')
    a.plot(t, [f(r['gps2_' + comp]) for r in rr], '.', color=C['gps2'], ms=3, label='GPS 2（VO 外推）')
    a.set_ylabel(f'{nm} (m)'); a.grid(alpha=.3)
    a.axvline(66.3, color='gray', lw=.6); a.text(66.5, .9, 'GPS 1 關閉', transform=a.get_xaxis_transform(), fontsize=8, va='top')
ax[0].legend(fontsize=8); ax[1].set_xlabel('SITL 時間 (s)')
fig.suptitle('圖 3　第 1 版失敗原因：用落後約 1 秒的 VO 速度外推，位置控制來回振盪且越來越大（±1 m → ±6 m）', fontsize=12)
fig.tight_layout(); fig.savefig(os.path.join(OUT, 'fig3_nav1_osc_zh.png'), dpi=110); plt.close(fig)

# fig4: fallback / lost timeline for the final run
rr = [r for r in D['vo'] if f(r['t']) >= 240]
t = [f(r['t']) for r in rr]
fig, ax = plt.subplots(3, 1, figsize=(12, 7.5), sharex=True, gridspec_kw={'height_ratios': [2, 1, 1]})
ax[0].plot(t, [err(r, 'ekf') for r in rr], color=C['ekf'], label='EKF − 真實 (m)')
ax[0].plot(t, [err(r, 'gps2') for r in rr], '.', color=C['gps2'], ms=2, label='GPS 2（VO）− 真實 (m)')
ax[0].set_ylabel('誤差 (m)'); ax[0].legend(fontsize=8); ax[0].grid(alpha=.3)
ax[1].step(t, [f(r['gps1_fix']) if r['gps1_fix'] else 0 for r in rr], where='post', color='k', label='GPS 1 fix')
ax[1].step(t, [f(r['gps2_fix']) if r['gps2_fix'] else 0 for r in rr], where='post', color=C['gps2'], label='GPS 2（VO）fix')
ax[1].set_ylabel('fix 類型'); ax[1].legend(fontsize=8); ax[1].grid(alpha=.3)
ax[2].step(t, [f(r['gps_primary']) if r['gps_primary'] else math.nan for r in rr], where='post', color='tab:purple', label='GPS_PRIMARY（1 = VO 導航）')
land = [f(r['t']) for r in rr if r['mode'] == 'LAND']
if land:
    for a in ax:
        a.axvspan(land[0], t[-1], color='orange', alpha=.12)
    ax[2].text(land[0] + 1, .5, '飛控 EKF failsafe → LAND', fontsize=9)
ax[2].set_ylim(-.2, 1.3); ax[2].set_ylabel('GPS_PRIMARY'); ax[2].legend(fontsize=8, loc='upper right'); ax[2].grid(alpha=.3)
ax[2].set_xlabel('SITL 時間 (s)')
ph0 = None
for r in rr:
    if r['phase'] != ph0:
        ph0 = r['phase']
        for a in ax:
            a.axvline(f(r['t']), color='gray', lw=.6)
        ax[0].text(f(r['t']) + 1, .95, {'denied': 'GPS1 關閉飛航線', 'home': '回起飛點懸停', 'fallback': 'GPS1 開、VO 中斷 6 s',
                                        'lost': 'GPS1 關、VO 永久中斷'}.get(ph0, ph0),
                   transform=ax[0].get_xaxis_transform(), va='top', fontsize=8)
fig.suptitle('圖 4　最終版：VO 中斷時退回 GPS 1、VO 恢復後切回；GPS 與 VO 都沒有時 EKF failsafe 降落', fontsize=12)
fig.tight_layout(); fig.savefig(os.path.join(OUT, 'fig4_fallback_zh.png'), dpi=110); plt.close(fig)
print('ok')
