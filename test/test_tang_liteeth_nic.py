#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Construction of tang_mega_138k_pro_liteeth_nic.py in each mode (no toolchain run)."""

import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]

spec   = importlib.util.spec_from_file_location("tang_liteeth_nic", ROOT / "tang_mega_138k_pro_liteeth_nic.py")
target = importlib.util.module_from_spec(spec)
spec.loader.exec_module(target)


def _run_fresh(code):
    """Run code in a fresh interpreter: litex_wr_nic.gateware.soc swaps LiteEth's MAC SRAM for its
    own at import time, which only works if no LiteEth MAC module was imported before (other test
    modules import them)."""
    script = f"""
import importlib.util, json
spec   = importlib.util.spec_from_file_location("t", {str(ROOT / "tang_mega_138k_pro_liteeth_nic.py")!r})
target = importlib.util.module_from_spec(spec)
spec.loader.exec_module(target)
{code}
"""
    r = subprocess.run([sys.executable, "-c", script], cwd=ROOT, capture_output=True, text=True)
    assert r.returncode == 0, r.stderr[-2000:]
    return json.loads(r.stdout.strip().splitlines()[-1])


def test_pcie_nic_on_the_rj45_port():
    r = _run_fresh("""
soc = target.BaseSoC(eth_phy="rgmii", with_pcie=True)
print(json.dumps(dict(
    nlanes     = soc.pcie_phy.nlanes,
    data_width = soc.pcie_phy.data_width,
    modules    = [n for n in ("ethmac0", "pcie_dma0", "pcie_dma1", "ptm_requester") if hasattr(soc, n)],
    ethmac0    = soc.mem_map["ethmac0"],
    sys_clk    = soc.sys_clk_freq,
)))
""")
    # Gowin x4 hard controller, 64-bit core datapath, one DMA per Ethernet port, and no PTM
    # requester (the Gowin IP has no PTM).
    assert (r["nlanes"], r["data_width"]) == (4, 64)
    assert r["modules"] == ["ethmac0", "pcie_dma0"]
    # The MAC buffers sit where the NIC driver expects them (BAR0).
    assert r["ethmac0"] == 0x0002_0000
    assert r["sys_clk"] == 75e6


def test_pcie_serdes_csr_and_clock_constraints(tmp_path):
    csr = tmp_path / "pcie_x4.csr"
    csr.write_text("upar_write_driver(0xb00000,0x00FFAA55)\n")
    r = _run_fresh(f"""
soc = target.BaseSoC(eth_phy="rgmii", with_pcie=True, pcie_serdes_csr={str(csr)!r})
toolchain = soc.platform.toolchain
print(json.dumps(dict(
    tcl     = toolchain.additional_tcl_commands,
    retime  = toolchain.options.get("serdesRetiming"),
    clocks  = {{str(name): pin for _, _, _, _, name, pin in toolchain.generated_clocks}},
)))
""")
    assert f"set_csr {csr}" in r["tcl"]
    assert r["retime"] == 1
    # The PLL outputs are declared on its pins, the PCIe clock under LitePCIe's false-path name.
    assert r["clocks"]["pcie_clk"] == "PLL/CLKOUT1" and "PLL/CLKOUT0" in r["clocks"].values()


def test_sfp_and_pcie_are_refused_until_the_serdes_configuration_is_combined():
    with pytest.raises(ValueError, match="combined"):
        target.BaseSoC(eth_phy="1000basex", with_pcie=True)


@pytest.mark.parametrize("sfp", [0, 1])
def test_sfp_link_check_is_unchanged(sfp):
    soc = target.BaseSoC(eth_phy="1000basex", sfp=sfp)
    assert soc.sys_clk_freq == 50e6
    assert not hasattr(soc, "pcie_phy")
    for name in ("link_up_events", "link_down_events", "tx_clk_freq", "rx_clk_freq"):
        assert hasattr(soc, name), name


def test_rgmii_link_check_measures_the_receive_clock():
    soc = target.BaseSoC(eth_phy="rgmii")
    assert hasattr(soc, "rx_clk_freq") and not hasattr(soc, "tx_clk_freq")
    assert not hasattr(soc, "pcie_phy")
