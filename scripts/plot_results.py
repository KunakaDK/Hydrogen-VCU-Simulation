"""Plots from the CSV traces written by vcu_sim. Usage: python scripts/plot_results.py results"""
import csv
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

STATES = ["OFF", "PRECHARGE", "CLOSE_MAIN", "READY", "LIMP", "SHUTDOWN", "SAFE_STATE"]


def load(path):
    rows = list(csv.DictReader(open(path)))
    out = {k: [] for k in rows[0]}
    for r in rows:
        for k, v in r.items():
            if k == "state":
                out[k].append(STATES.index(v))
            else:
                out[k].append(float(v))
    return out


def overview(res: Path):
    d = load(res / "trace_nominal_power_follower.csv")
    t = d["t"]
    fig, ax = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    ax[0].plot(t, d["target_kmh"], color="#9aa5b1", lw=1.2, label="target")
    ax[0].plot(t, d["speed_kmh"], color="#1f3a5f", lw=1.0, label="vehicle")
    ax[0].set_ylabel("speed [km/h]")
    ax[0].legend(loc="upper right", frameon=False)
    ax[1].plot(t, d["motor_kw"], color="#1f3a5f", lw=0.8, label="motor (electrical)")
    ax[1].plot(t, d["fc_kw"], color="#2e8b57", lw=1.2, label="fuel cell via DC/DC")
    ax[1].plot(t, d["batt_kw"], color="#c0504d", lw=0.8, alpha=0.8, label="battery")
    ax[1].axhline(0, color="black", lw=0.5)
    ax[1].set_ylabel("power [kW]")
    ax[1].legend(loc="upper right", frameon=False, ncol=3)
    ax[2].plot(t, [s * 100 for s in d["soc"]], color="#1f3a5f")
    ax[2].set_ylabel("SOC [%]")
    ax[2].set_xlabel("time [s]")
    fig.suptitle("Nominal drive cycle, power-follower energy management")
    fig.tight_layout()
    fig.savefig(res / "nominal_overview.png", dpi=130)
    plt.close(fig)


def compare(res: Path):
    a = load(res / "trace_nominal_power_follower.csv")
    b = load(res / "trace_nominal_thermostat.csv")
    fig, ax = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
    ax[0].plot(a["t"], a["fc_kw"], color="#2e8b57", lw=1, label="power follower")
    ax[0].plot(b["t"], b["fc_kw"], color="#d08c2b", lw=1, label="thermostat")
    ax[0].set_ylabel("fuel-cell power [kW]")
    ax[0].legend(frameon=False)
    ax[1].plot(a["t"], [s * 100 for s in a["soc"]], color="#2e8b57", label="power follower")
    ax[1].plot(b["t"], [s * 100 for s in b["soc"]], color="#d08c2b", label="thermostat")
    ax[1].set_ylabel("SOC [%]")
    ax[1].set_xlabel("time [s]")
    fig.suptitle("Energy-management strategies on the same cycle")
    fig.tight_layout()
    fig.savefig(res / "ems_comparison.png", dpi=130)
    plt.close(fig)


def fault(res: Path, name: str, t0: float, t1: float, title: str):
    d = load(res / f"trace_{name}.csv")
    idx = [i for i, t in enumerate(d["t"]) if t0 <= t <= t1]
    t = [d["t"][i] for i in idx]
    fig, ax = plt.subplots(3, 1, figsize=(9, 6), sharex=True)
    ax[0].step(t, [d["state"][i] for i in idx], where="post", color="#1f3a5f")
    ax[0].set_yticks(range(len(STATES)))
    ax[0].set_yticklabels(STATES, fontsize=7)
    ax[0].set_ylabel("VCU state")
    ax[1].plot(t, [d["torque_req_nm"][i] for i in idx], color="#c0504d")
    ax[1].set_ylabel("torque request [Nm]")
    ax[2].step(t, [d["main"][i] for i in idx], where="post", color="#2e8b57", label="main contactor")
    ax[2].step(t, [1 if d["fc_kw"][i] > 0 else 0 for i in idx], where="post", color="#d08c2b", label="fuel cell delivering")
    ax[2].set_ylabel("on / off")
    ax[2].legend(frameon=False, fontsize=8)
    ax[2].set_xlabel("time [s]")
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(res / f"fault_{name}.png", dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    res = Path(sys.argv[1] if len(sys.argv) > 1 else "results")
    overview(res)
    compare(res)
    fault(res, "bms_can_timeout", 195, 205, "BMS stops transmitting at 200 s: SAFE_STATE")
    fault(res, "fuel_cell_fault", 295, 320, "Fuel-cell fault at 300 s: LIMP mode on the battery")
    fault(res, "precharge_failure", 0, 5, "Open precharge circuit: SAFE_STATE after 2 s")
    print("plots written to", res)
