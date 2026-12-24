#!/usr/bin/env python3

#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""LiteEth on Tang Mega 138K Pro: SFP link check, or PCIe NIC on the dock's RJ45 port (no White Rabbit).

Link check (default): the same GW5 SerDes lane and dock reference clock as
tang_mega_138k_pro_wr.py (MS5351 PLL0, 100 MHz on Q1 REFCLK1), but with LiteEth's own 1000BASE-X
PCS and autonegotiation instead of the WR endpoint. It checks the SFP physical layer against any
1000BASE-X peer (e.g. acorn_liteeth_nic.py) without WR firmware, clock actuators or a host
Ethernet interface. `--eth-phy rgmii` checks the dock's RJ45 port (RGMII PHY) the same way.

PCIe NIC (`--with-pcie`): the dock's PCIe x4 edge (Gowin hard controller, LitePCIe GW5APCIEPHY)
carries a LiteEth MAC on the RJ45 port to the host, with the NIC driver of this repository. The SFP
ports cannot be combined with PCIe yet: both go through the GW5 SerDes, which needs one combined
configuration for its quads.

Host access is UARTBone on the debugger's second UART interface:

    litex_server --uart --uart-port /dev/serial/by-id/FPGA_UART --uart-baudrate 115200

Link-check CSRs (1000BASE-X): ethphy_status (pll_lock, cdr_lock, aligned, link_up),
ethphy_pcs_status (link_up, is_sgmii, config_reg = link partner ability word),
link_up_events/link_down_events and tx/rx_clk_freq_value (SerDes clocks in Hz, about 125 MHz).
LEDs: 0 = PLL lock, 1 = CDR lock, 2 = comma alignment, 3 = PCS link up. With RGMII,
rx_clk_freq_value measures the PHY's receive clock (125/25/2.5 MHz at 1000/100/10 Mbps).
PCIe NIC CSRs: pcie_phy_link_status (status, rate, width, ltssm). LEDs: 0 = PCIe link up.
"""

import argparse
import os

from migen import *
from migen.genlib.cdc import MultiReg
from migen.genlib.resetsync import AsyncResetSynchronizer

from litex.gen import *

from litex.build.io import DDROutput

from litex.soc.interconnect.csr import CSRStatus
from litex.soc.cores.clock.gowin_gw5a import GW5APLL
from litex.soc.cores.freqmeter import FreqMeter
from litex.soc.integration.builder import Builder

from litex_boards.platforms import sipeed_tang_mega_138k_pro

from liteeth.phy.gw5_1000basex import GW5_1000BASEX
from liteeth.phy.gw5rgmii import LiteEthPHYRGMII

from litepcie.phy.gw5apciephy import GW5APCIEPHY
from litepcie.software import generate_litepcie_software_headers

from litex_wr_nic.gateware.soc import LiteXWRNICSoC

# CRG ----------------------------------------------------------------------------------------------

class CRG(LiteXModule):
    def __init__(self, platform, sys_clk_freq, with_pcie=False, with_rgmii=False, pcie_rst_n=None):
        self.cd_sys = ClockDomain()
        self.cd_por = ClockDomain(reset_less=True)

        # # #

        # Power-on reset.
        clk50 = platform.request("clk50")
        por   = Signal(16, reset=2**16 - 1)
        self.comb += self.cd_por.clk.eq(clk50)
        self.sync.por += If(por != 0, por.eq(por - 1))

        if with_pcie:
            # PLL: system clock and the 125 MHz PCIe controller clock (crg_pcie, used by
            # GW5APCIEPHY).
            self.cd_crg_pcie = ClockDomain()
            self.pll = pll = GW5APLL(devicename=platform.devicename, device=platform.device, name="PLL")
            pll.vco_freq_range = (650e6, 1300e6) # GW5AST-138 PLL limits (Gowin UG306).
            self.comb += pll.reset.eq(por != 0)
            pll.register_clkin(clk50, 50e6)
            pll.create_clkout(self.cd_sys,      sys_clk_freq, with_reset=False)
            pll.create_clkout(self.cd_crg_pcie, 125e6, with_reset=False)
            # The NIC resets while the host holds PERST# (its reboots), so the MAC, the DMAs and the
            # PHY's sys-side datapath restart clean: the dock runs on its own supply and otherwise
            # keeps a state left by a failed transfer across host reboots.
            self.specials += AsyncResetSynchronizer(self.cd_sys, ~pll.locked | ~pcie_rst_n)
            # Declare the PLL outputs on the PLL pins (Gowin does not take PLL output nets as
            # clocks). The PCIe clock is named pcie_clk: LitePCIe's false paths refer to it.
            config = pll.compute_config()
            for n, cd, name in ((0, self.cd_sys, None), (1, self.cd_crg_pcie, "pcie_clk")):
                platform.add_generated_clock_constraint(cd.clk, clk50,
                    divide_by   = config["idiv"]*config[f"odiv{n}"],
                    multiply_by = config["fdiv"]*config["mdiv"],
                    name        = name,
                    pin         = f"PLL/CLKOUT{n}",
                )
        else:
            # The 50 MHz oscillator directly as the system clock.
            assert sys_clk_freq == 50e6
            self.comb += self.cd_sys.clk.eq(clk50)
            self.specials += AsyncResetSynchronizer(self.cd_sys, por != 0)

        if with_rgmii:
            # The dock's Ethernet PHY takes its 25 MHz reference from the FPGA (ephy_clk).
            clk25 = Signal()
            self.specials += Instance("CLKDIV",
                p_DIV_MODE = "2",
                i_HCLKIN   = clk50,
                i_RESETN   = 1,
                i_CALIB    = 0,
                o_CLKOUT   = clk25,
            )
            self.specials += DDROutput(1, 0, platform.request("ephy_clk"), clk25)

# BaseSoC ------------------------------------------------------------------------------------------

class BaseSoC(LiteXWRNICSoC):
    def __init__(self, eth_phy="1000basex", sfp=0, with_pcie=False, sys_clk_freq=None,
        pcie_serdes_csr=None, with_pcie_analyzer=False, analyzer_csv="analyzer.csv"):
        if with_pcie and eth_phy == "1000basex":
            raise ValueError("The SFP ports and PCIe both use the GW5 SerDes, which needs a combined "
                "configuration that is not supported yet: use --eth-phy rgmii with --with-pcie.")
        if sys_clk_freq is None:
            sys_clk_freq = 75e6 if with_pcie else 50e6
        platform = sipeed_tang_mega_138k_pro.Platform()

        # CRG / SoC --------------------------------------------------------------------------------
        pcie_pads = platform.request("pcie") if with_pcie else None
        self.crg = CRG(platform, sys_clk_freq, with_pcie=with_pcie, with_rgmii=eth_phy == "rgmii",
            pcie_rst_n = None if pcie_pads is None else pcie_pads.rst_n)
        if with_pcie:
            ident = "LitePCIe/LiteEth NIC with Tang Mega 138K Pro (RJ45)"
        elif eth_phy == "rgmii":
            ident = "LiteEth RGMII link check on Tang Mega 138K Pro (RJ45)"
        else:
            ident = f"LiteEth 1000BASE-X link check on Tang Mega 138K Pro (SFP{sfp})"
        LiteXWRNICSoC.__init__(self, platform, sys_clk_freq, ident=ident, ident_version=True)
        self.add_uartbone(baudrate=115200)

        # Ethernet PHY -----------------------------------------------------------------------------
        if eth_phy == "rgmii":
            self.ethphy = LiteEthPHYRGMII(
                clock_pads = platform.request("eth_clocks"),
                pads       = platform.request("eth"),
                tx_delay   = 2e-9,
                rx_delay   = 2e-9,
            )
        else:
            sfp_pads = platform.request("sfp", sfp)
            self.comb += sfp_pads.tx_disable.eq(0)
            self.ethphy = GW5_1000BASEX(platform, lane=sfp)
            self.ethphy.pcs.add_csr(sys_clk_freq)
            platform.add_period_constraint(self.ethphy.cd_eth_tx.clk, 1e9/125e6)
            platform.add_period_constraint(self.ethphy.cd_eth_rx.clk, 1e9/125e6)
            # sys is the clk50 pad itself: constrain against the pad clock.
            platform.add_false_path_constraints(platform.lookup_request("clk50"),
                self.ethphy.cd_eth_tx.clk, self.ethphy.cd_eth_rx.clk)

        # PCIe NIC ---------------------------------------------------------------------------------
        if with_pcie:
            # x4 Gowin hard controller on the dock's PCIe edge (reference clock on Q0 REFCLK0);
            # its prebuilt IP has no PTM and reports class 05/80, Gowin ID 22c2:1100.
            self.pcie_phy = GW5APCIEPHY(platform, pcie_pads,
                nlanes     = 4,
                data_width = 64,
                cd         = "sys",
                bar0_size  = 0x100000,
                # Whole TLPs to the hard IP (no bubbles inside a TLP after the sys->pcie crossing)
                # and TL counters readable over UARTBone. "two_cycle" deadlocks this hard IP: it
                # held tl_tx_wait so that no beat was ever taken (first CplD never sent).
                with_tx_packet_buffer = True,
                tx_wait_mode          = "same_cycle",
                with_tl_counters      = True,
            )
            # PERST# has no pull-up on the dock: standalone it would float and hold the NIC in reset.
            platform.toolchain.additional_cst_commands.append('IO_PORT "pcie_rst_n" PULL_MODE=UP;')
            self.add_pcie_nic(pcie_phy=self.pcie_phy, eth_phys=[self.ethphy], with_ptm=False)
            # The GW5 SerDes needs a configuration (csr) for its PCIe quad; the LitePCIe IP has
            # none yet, so it is given here. serdesRetiming relaxes the hard-block paths.
            platform.toolchain.options["serdesRetiming"] = 1
            if pcie_serdes_csr is not None:
                platform.toolchain.additional_tcl_commands.append(
                    f"set_csr {os.path.abspath(pcie_serdes_csr)}")
            self.comb += platform.request("led_n", 0).eq(~self.pcie_phy._link_status.fields.status)
            if with_pcie_analyzer:
                # TLP streams at the Gowin hard IP boundary (pcie domain): with the same-cycle
                # handshake, tx.ready is ~tl_tx_wait, so this shows how wait answers valid.
                from litescope import LiteScopeAnalyzer
                tx = self.pcie_phy.tx_datapath.source
                rx = self.pcie_phy.rx_datapath.sink
                self.analyzer = LiteScopeAnalyzer([
                        tx.valid, tx.first, tx.last, tx.ready, tx.be, tx.dat[:32],
                        rx.valid, rx.first, rx.last, rx.ready, rx.dat[:32],
                    ],
                    depth        = 256,
                    clock_domain = "pcie",
                    samplerate   = 125e6,
                    csr_csv      = analyzer_csv,
                )
            return

        # Link Events (1000BASE-X) -----------------------------------------------------------------
        if eth_phy == "1000basex":
            link_up   = Signal()
            link_up_d = Signal()
            self.specials += MultiReg(self.ethphy.link_up, link_up)
            self.link_up_events   = CSRStatus(32, description="PCS link-up transitions since reset.")
            self.link_down_events = CSRStatus(32, description="PCS link-down transitions since reset.")
            self.sync += [
                link_up_d.eq(link_up),
                If(link_up & ~link_up_d, self.link_up_events.status.eq(self.link_up_events.status + 1)),
                If(~link_up & link_up_d, self.link_down_events.status.eq(self.link_down_events.status + 1)),
            ]

        # Diagnostics ------------------------------------------------------------------------------
        # PHY clocks in Hz over a one-second sys window: a wrong dock reference shows here even
        # while the SerDes reports PLL/CDR lock; with RGMII the receive clock gives the link speed.
        if eth_phy == "1000basex":
            self.tx_clk_freq = FreqMeter(int(sys_clk_freq), clk=self.ethphy.cd_eth_tx.clk)
            self.rx_clk_freq = FreqMeter(int(sys_clk_freq), clk=self.ethphy.cd_eth_rx.clk)
        else:
            self.rx_clk_freq = FreqMeter(int(sys_clk_freq), clk=ClockSignal("eth_rx"))

        # Leds (active low) ------------------------------------------------------------------------
        if eth_phy == "1000basex":
            status = Signal(4)
            self.specials += MultiReg(Cat(self.ethphy.pll_lock, self.ethphy.cdr_lock,
                self.ethphy.aligned, self.ethphy.link_up), status)
            for i in range(4):
                self.comb += platform.request("led_n", i).eq(~status[i])

# Build --------------------------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--build",      action="store_true",                 help="Build the bitstream.")
    parser.add_argument("--load",       action="store_true",                 help="Load the bitstream.")
    parser.add_argument("--eth-phy",    default="1000basex", choices=["1000basex", "rgmii"],
        help="Ethernet port: SFP (1000basex, default) or the dock's RJ45 port (rgmii).")
    parser.add_argument("--sfp",        default=0, type=int, choices=[0, 1], help="SFP cage (default: 0).")
    parser.add_argument("--with-pcie",  action="store_true",
        help="PCIe NIC on the dock's PCIe x4 edge (requires --eth-phy rgmii).")
    parser.add_argument("--pcie-serdes-csr", default=None,
        help="GW5 SerDes configuration (.csr) for the PCIe quad, loaded with set_csr; Gowin "
             "requires one and the LitePCIe IP does not provide it yet.")
    parser.add_argument("--with-pcie-analyzer", action="store_true",
        help="LiteScope capture of the TLP streams at the Gowin PCIe hard IP (over UARTBone).")
    parser.add_argument("--sys-clk-freq", default=None, type=float,
        help="System clock frequency (default: 50 MHz, 75 MHz with --with-pcie).")
    parser.add_argument("--output-dir", default=None,                        help="Build output directory.")
    parser.add_argument("--skip-software-headers", action="store_true",
        help="With --with-pcie, do not overwrite the checked-in PCIe software headers.")
    args = parser.parse_args()

    try:
        soc = BaseSoC(eth_phy=args.eth_phy, sfp=args.sfp, with_pcie=args.with_pcie,
            sys_clk_freq=args.sys_clk_freq, pcie_serdes_csr=args.pcie_serdes_csr,
            with_pcie_analyzer=args.with_pcie_analyzer,
            analyzer_csv=os.path.join(args.output_dir or ".", "analyzer.csv"))
    except ValueError as e:
        parser.error(str(e))
    builder = Builder(soc, output_dir=args.output_dir,
        csr_csv=None if args.output_dir is None else f"{args.output_dir}/csr.csv")
    builder.build(run=args.build)

    if args.with_pcie and not args.skip_software_headers:
        generate_litepcie_software_headers(soc, os.path.join(os.path.dirname(__file__),
            "litex_wr_nic", "software", "kernel"))

    if args.load:
        soc.platform.create_programmer().load_bitstream(builder.get_bitstream_filename(mode="sram"))

if __name__ == "__main__":
    main()
