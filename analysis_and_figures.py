"""Statistics and Figures 2-4 for: Does vehicle size change which planner and controller matter?

Usage:  python analysis/analysis_and_figures.py results/experiment_results.csv
Needs:  numpy, pandas, scipy, statsmodels, matplotlib
Writes: stats_tests.csv, Fig2_success_path.png, Fig3_controllers.png, Fig4_computation_failures.png
        next to this script.
"""
import sys
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from scipy import stats
from statsmodels.stats.multitest import multipletests
from statsmodels.stats.proportion import proportion_confint
from statsmodels.stats.contingency_tables import mcnemar

OUT = Path(__file__).resolve().parent
d = pd.read_csv(sys.argv[1] if len(sys.argv) > 1 else OUT.parent / "results" / "experiment_results.csv")
d["veh"] = d.arac.map({"kucuk": "Small", "orta": "Medium"})
d["plan"] = d.plan_tur.map({"rrtstar": "RRT*", "dstarlite": "DSL"})
d["ctrl"] = d.kont_tur.map({"purepursuit": "PP", "mpc": "MPC"})
d["dens"] = d.yogunluk.map({"dusuk": "Low", "orta": "Medium", "yuksek": "High"})
d["map"] = d.yogunluk + "_" + d.tohum.astype(str)
d["succ"] = d.basari_erisilebilir
D = ["Low", "Medium", "High"]

plt.rcParams.update({"font.size": 9, "axes.labelsize": 9, "axes.titlesize": 9, "legend.fontsize": 8,
                     "xtick.labelsize": 7, "ytick.labelsize": 7, "axes.spines.top": False,
                     "axes.spines.right": False, "axes.titlelocation": "left", "legend.frameon": False,
                     "savefig.dpi": 400, "savefig.bbox": "tight", "pdf.fonttype": 42})


def letter(ax, s):
    ax.text(-0.18, 1.02, s, transform=ax.transAxes, fontsize=10, fontweight="bold", va="bottom")


def wil(x):
    """Wilcoxon signed-rank on paired log ratios; returns n, p, matched-pairs rank-biserial r."""
    x = np.asarray(x, float)
    x = x[~np.isnan(x)]
    p = stats.wilcoxon(x).pvalue
    nz = x[x != 0]
    rk = stats.rankdata(np.abs(nz))
    return len(x), p, (rk[nz > 0].sum() - rk[nz < 0].sum()) / rk.sum()


# ---------------- statistics ----------------
rows = []
w = d.pivot_table(index=["map", "dens", "veh", "ctrl"], columns="plan",
                  values=["yol_oran", "succ", "plan_top"], aggfunc="first")
w2 = d.pivot_table(index=["map", "dens", "veh", "plan"], columns="ctrl",
                   values=["ey_W", "efor"], aggfunc="first")
for v in ["Small", "Medium"]:
    for de in D:
        s = w.xs((de, v), level=("dens", "veh"))
        ok = (s["succ"]["RRT*"] == 1) & (s["succ"]["DSL"] == 1)
        lr = np.log(s["yol_oran"]["RRT*"][ok] / s["yol_oran"]["DSL"][ok])
        rows.append(("path ratio RRT*/DSL", v, de, *wil(lr), np.exp(np.median(lr))))
        lt = np.log(s["plan_top"]["RRT*"] / s["plan_top"]["DSL"])
        rows.append(("planning time RRT*/DSL", v, de, *wil(lt), np.exp(np.median(lt))))
        s2 = w2.xs((de, v), level=("dens", "veh"))
        le = np.log(s2["ey_W"]["PP"] / s2["ey_W"]["MPC"])
        rows.append(("ey/W PP/MPC", v, de, *wil(le), np.exp(np.median(le))))
        lf = np.log(s2["efor"]["MPC"] / s2["efor"]["PP"])
        rows.append(("effort MPC/PP", v, de, *wil(lf), np.exp(np.median(lf))))
R = pd.DataFrame(rows, columns=["metric", "vehicle", "density", "n", "p", "r_rb", "median_ratio"])
R["p_holm"] = multipletests(R.p, method="holm")[1]

# vehicle x planner interaction on log path ratio, paired by field x controller
w3 = d.pivot_table(index=["map", "dens", "ctrl"], columns=["veh", "plan"], values=["yol_oran", "succ"], aggfunc="first")
for de in D:
    s = w3.xs(de, level="dens")
    ok = (s["succ"] == 1).all(axis=1)
    gS = np.log(s["yol_oran"]["Small"]["RRT*"] / s["yol_oran"]["Small"]["DSL"])[ok]
    gM = np.log(s["yol_oran"]["Medium"]["RRT*"] / s["yol_oran"]["Medium"]["DSL"])[ok]
    n, p, r = wil(gM - gS)
    R.loc[len(R)] = ["interaction vehicle x planner (path)", "Medium-Small", de, n, p, r, np.nan, np.nan]

# success: exact McNemar
H = d[(d.veh == "Medium") & (d.dens == "High")]
for name, piv, a, b in [("success planner (Medium, High)", H.pivot_table(index=["tohum", "ctrl"], columns="plan", values="succ"), "RRT*", "DSL"),
                        ("success controller (Medium, High)", H.pivot_table(index=["tohum", "plan"], columns="ctrl", values="succ"), "PP", "MPC"),
                        ("success vehicle (all)", d.pivot_table(index=["map", "plan", "ctrl"], columns="veh", values="succ"), "Medium", "Small")]:
    t = pd.crosstab(piv[a], piv[b]).reindex(index=[0, 1], columns=[0, 1], fill_value=0).values
    R.loc[len(R)] = [name, f"{a} vs {b}", "", len(piv), mcnemar(t, exact=True).pvalue, np.nan, np.nan, np.nan]
R.to_csv(OUT / "stats_tests.csv", index=False)
print(R.to_string())

# ---------------- figures ----------------
CP = {"DSL": "#0072B2", "RRT*": "#D55E00"}
PL = {"DSL": "D* Lite", "RRT*": "RRT*"}
VM = {"Small": dict(marker="o", ls="-"), "Medium": dict(marker="s", ls="--")}
VL = {"Small": "small (0.26 m)", "Medium": "medium (0.99 m)"}
xd = np.array([5, 10, 15])
off = {"Small": -0.35, "Medium": 0.35}


def eb(ax, x, m, lo, hi, color, v, **k):
    yerr = np.clip(np.array([lo, hi], float), 0, None)
    ax.errorbar(x, m, yerr=yerr, color=color, mfc="white" if v == "Medium" else color,
                ms=4.5, lw=1.2, capsize=2, **VM[v], **k)


# Figure 2
fig, axs = plt.subplots(1, 3, figsize=(7.0, 2.55), constrained_layout=True)
for v in ["Small", "Medium"]:
    for p in ["DSL", "RRT*"]:
        xs = xd + off[v] + (0.12 if p == "RRT*" else -0.12)
        m, lo, hi, pm, plo, phi = [], [], [], [], [], []
        for de in D:
            x = d[(d.veh == v) & (d.plan == p) & (d.dens == de)]
            k, n = x.succ.sum(), len(x)
            a, b = proportion_confint(k, n, method="wilson")
            m.append(100 * k / n); lo.append(100 * (k / n - a)); hi.append(100 * (b - k / n))
            y = x[x.succ == 1].yol_oran
            pm.append(y.median()); plo.append(y.median() - y.quantile(.25)); phi.append(y.quantile(.75) - y.median())
        eb(axs[0], xs, m, lo, hi, CP[p], v)
        eb(axs[1], xs, pm, plo, phi, CP[p], v, label=f"{PL[p]}, {VL[v]}")
axs[0].set(ylim=(48, 103), ylabel="Mission success (%)", title="Only the medium vehicle fails,\nand only at 15 %")
axs[1].set(ylabel="Path length ratio", title="Paths lengthen with density\nand vehicle size")
axs[1].text(0.02, 0.98, "↓ lower = better", transform=axs[1].transAxes, va="top", fontsize=8, color="0.45")
rng = np.random.default_rng(0)
VC = {"Small": "#4d4d4d", "Medium": "#000000"}
for v in ["Small", "Medium"]:
    m, lo, hi = [], [], []
    for de in D:
        s = w.xs((de, v), level=("dens", "veh"))
        ok = (s["succ"]["RRT*"] == 1) & (s["succ"]["DSL"] == 1)
        lr = np.log(s["yol_oran"]["RRT*"][ok] / s["yol_oran"]["DSL"][ok]).values
        bs = [np.median(rng.choice(lr, len(lr))) for _ in range(4000)]
        mm = np.exp(np.median(lr)); a, b = np.exp(np.percentile(bs, [2.5, 97.5]))
        m.append(100 * (mm - 1)); lo.append(100 * (mm - a)); hi.append(100 * (b - mm))
    eb(axs[2], xd + (0.25 if v == "Medium" else -0.25), m, lo, hi, VC[v], v)
    axs[2].text(xd[-1] + 0.9, m[-1], v.lower(), va="center", fontsize=8, color=VC[v])
axs[2].axhline(0, color="0.6", lw=0.6)
axs[2].set(xlim=(3, 18.6), ylabel="RRT* extra path (%)", title="Planner choice matters more\nfor the larger vehicle")
for ax, s in zip(axs, "abc"):
    ax.set_xticks(xd); ax.set_xlabel("Obstacle density (% of field)"); letter(ax, s)
axs[0].margins(x=0.08); axs[1].margins(x=0.08)
h, lab = axs[1].get_legend_handles_labels()
fig.legend(h, lab, loc="lower center", ncol=2, bbox_to_anchor=(0.5, -0.2), handlelength=2.4, columnspacing=2.5)
fig.savefig(OUT / "Fig2_success_path.png")

# Figure 3
CC = {"PP": "#999999", "MPC": "#009E73"}
fig, axs = plt.subplots(1, 2, figsize=(7.0, 2.6), constrained_layout=True)
pos, data, cols = [], [], []
for i, v in enumerate(["Small", "Medium"]):
    for j, c in enumerate(["PP", "MPC"]):
        pos.append(i * 2.6 + j); data.append(d[(d.veh == v) & (d.ctrl == c)].ey_W.values); cols.append(CC[c])
bp = axs[0].boxplot(data, positions=pos, widths=0.7, patch_artist=True, showfliers=False, medianprops=dict(color="k"))
for b_, c_ in zip(bp["boxes"], cols):
    b_.set_facecolor(c_); b_.set_alpha(0.85)
rng = np.random.default_rng(1)
for p_, x in zip(pos, data):
    axs[0].scatter(p_ + rng.uniform(-0.25, 0.25, len(x)), x, s=2, color="k", alpha=0.25, lw=0, zorder=3)
axs[0].set_xticks([0.5, 3.1]); axs[0].set_xticklabels(["small vehicle", "medium vehicle"])
axs[0].set(ylabel="RMS lateral error / width", title="MPC tracks 2–3.6× more tightly")
axs[0].text(0.98, 0.98, "↓ lower = better", transform=axs[0].transAxes, ha="right", va="top", fontsize=8, color="0.45")
for c in ["PP", "MPC"]:
    axs[0].bar(0, 0, color=CC[c], label={"PP": "Pure Pursuit", "MPC": "MPC"}[c])
axs[0].legend(loc="upper center", bbox_to_anchor=(0.45, 0.9))
w2r = w2.reset_index(); w2r["r"] = w2r["efor"]["MPC"] / w2r["efor"]["PP"]
pos, data = [], []
for i, v in enumerate(["Small", "Medium"]):
    for j, de in enumerate(D):
        pos.append(i * 3.8 + j); data.append(w2r[(w2r.veh == v) & (w2r.dens == de)]["r"].values)
bp = axs[1].boxplot(data, positions=pos, widths=0.7, patch_artist=True, showfliers=False, medianprops=dict(color="k"))
for k_, b_ in enumerate(bp["boxes"]):
    b_.set_facecolor(CC["MPC"]); b_.set_alpha([0.35, 0.6, 0.85][k_ % 3])
for p_, x in zip(pos, data):
    axs[1].scatter(p_ + rng.uniform(-0.25, 0.25, len(x)), x, s=2, color="k", alpha=0.3, lw=0, zorder=3)
axs[1].axhline(1, color="0.5", lw=0.7, ls=":")
axs[1].set_xticks(pos); axs[1].set_xticklabels(["5", "10", "15"] * 2)
axs[1].text(1, -0.2, "small vehicle", transform=axs[1].get_xaxis_transform(), ha="center", fontsize=8)
axs[1].text(4.8, -0.2, "medium vehicle", transform=axs[1].get_xaxis_transform(), ha="center", fontsize=8)
axs[1].set_xlabel("Obstacle density (%)", labelpad=18)
axs[1].set(ylabel="Effort ratio, MPC / PP", title="…at 1.6–2.2× the steering effort", yscale="log")
axs[1].set_yticks([0.5, 1, 2, 4]); axs[1].set_yticklabels(["0.5", "1", "2", "4"]); axs[1].minorticks_off()
for ax, s in zip(axs, "ab"):
    letter(ax, s)
fig.savefig(OUT / "Fig3_controllers.png")

# Figure 4
fig, axs = plt.subplots(1, 2, figsize=(7.0, 2.7), constrained_layout=True, gridspec_kw=dict(width_ratios=[1.45, 1]))
pos, data, cols = [], [], []
for i, v in enumerate(["Small", "Medium"]):
    for j, de in enumerate(D):
        for q, p in enumerate(["DSL", "RRT*"]):
            pos.append(i * 7.4 + j * 2.3 + q * 0.9)
            data.append(d[(d.veh == v) & (d.dens == de) & (d.plan == p)].plan_top.values); cols.append(CP[p])
bp = axs[0].boxplot(data, positions=pos, widths=0.75, patch_artist=True, showfliers=False, medianprops=dict(color="k"))
for b_, c_ in zip(bp["boxes"], cols):
    b_.set_facecolor(c_); b_.set_alpha(0.8)
rng = np.random.default_rng(2)
for p_, x in zip(pos, data):
    axs[0].scatter(p_ + rng.uniform(-0.25, 0.25, len(x)), x, s=1.5, color="k", alpha=0.3, lw=0, zorder=3)
axs[0].set_yscale("log"); axs[0].set_yticks([0.1, 1, 10, 100]); axs[0].set_yticklabels(["0.1", "1", "10", "100"])
ctr = [np.mean(pos[i * 6 + j * 2:i * 6 + j * 2 + 2]) for i in range(2) for j in range(3)]
axs[0].set_xticks(ctr); axs[0].set_xticklabels(["5", "10", "15"] * 2)
axs[0].text(np.mean(ctr[:3]), -0.22, "small vehicle", transform=axs[0].get_xaxis_transform(), ha="center", fontsize=8)
axs[0].text(np.mean(ctr[3:]), -0.22, "medium vehicle", transform=axs[0].get_xaxis_transform(), ha="center", fontsize=8)
axs[0].set_xlabel("Obstacle density (%)", labelpad=20)
axs[0].set(ylabel="Total planning time per mission (s)", title="D* Lite plans 8–18× faster than RRT*", ylim=(0.05, 150))
for p in ["DSL", "RRT*"]:
    axs[0].bar(0, 0, color=CP[p], alpha=0.8, label=PL[p])
axs[0].legend(loc="upper left", ncol=2)
H = H.copy()
H["cause"] = np.select([H.carpisma == 1, H.durum == "zaman_asimi", H.succ == 0],
                       ["collision", "time-out", "target judged unreachable"], "success")
CK = {"target judged unreachable": "#56B4E9", "time-out": "#E69F00", "collision": "#000000"}
combos = [("DSL", "PP"), ("DSL", "MPC"), ("RRT*", "PP"), ("RRT*", "MPC")]
y = np.arange(4)[::-1]; left = np.zeros(4)
for c in CK:
    vals = np.array([((H.plan == p) & (H.ctrl == k) & (H.cause == c)).sum() for p, k in combos])
    axs[1].barh(y, vals, left=left, color=CK[c], label=c, height=0.6); left += vals
for yy, t in zip(y, left):
    axs[1].text(t + 0.2, yy, f"{int(t)}/30", va="center", fontsize=7)
axs[1].set_yticks(y); axs[1].set_yticklabels([f"{PL[p]} + {k}" for p, k in combos])
axs[1].set(xlabel="Failed missions (of 30)", xlim=(0, 11), title="Medium vehicle, 15 % density:\nwhy missions fail")
axs[1].legend(loc="upper center", bbox_to_anchor=(0.4, -0.24), ncol=2, fontsize=7)
for ax, s in zip(axs, "ab"):
    letter(ax, s)
fig.savefig(OUT / "Fig4_computation_failures.png")
print("figures written to", OUT)
