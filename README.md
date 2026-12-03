# Simulator for Network Transfer Accelerator (NTX)

This is a full-system simulator based on gem5, developed to model the Network Transfer Accelerator
(NTX) proposed in the paper, *Accelerating End-Host Networking for CXL-NICs*, HPCA'27. It reproduces
the evaluation of the paper in two parts:

| Part | Reproduces | Docker image | Time |
|---|---|---|---|
| gem5 simulations | Fig. 6a, 6b, 7b, 8, 9a, 9b, 9c, 10a and 10b | `ntx-gem5` (`ntx-gem5.tar`) | about 630 hours on one CPU core |
| RTL synthesis and analysis (`hardware/`) | Table II and the 2.0 GHz timing (§IV-F) | `ntx-rtl` (`hardware/ntx-rtl.tar`) | about 1 hour |

Requirements: x86-64 Linux with Docker, at least 32 GB of memory (for one gem5 simulation at a time),
and 40 GB of disk.

The checkpoints, disk images, packet traces and Docker images needed for the experiments are not in
this git repository. Download `ntx-artifact.tar.xz` (4.3 GB) from Zenodo
(https://doi.org/10.5281/zenodo.24772162), which contains this repository with these files, and
extract it (a few minutes, 12.9 GB):

```bash
tar -xJf ntx-artifact.tar.xz && cd ntx-artifact
```

## gem5 simulations

The simulator is gem5 v21.1.0.2 (full-system ARM) extended with NTX, a CXL NIC and a load generator.
Each gem5 simulation restores a checkpoint of a guest running DPDK, offers traffic at a fixed rate, and
uses one CPU core and 1.5-22 GB of memory.

### Setup

```bash
docker load -i ntx-gem5.tar      # image ntx-gem5, built from Dockerfile
./scripts/docker_run.sh          # shell in the container, repository at /ntx-artifact
./scripts/build_gem5.sh          # in the container, 7-15 minutes
./scripts/get_resources.sh       # in the container: checks resources/ against resources/MANIFEST.tsv
```

### Running

In the container:

```bash
FIGS="fig6a fig6b fig7b-8 fig9a fig9b fig9c fig10a fig10b"
./scripts/run_simulations.sh $FIGS           # MAX_PROCESSES simulations at a time (default: all CPUs)
./scripts/run_simulations.sh --status $FIGS
./scripts/aggregate_results.sh $FIGS         # tables and figures in outputs/<fig>/
```

Each figure can also be run separately by its name. When restarted, `run_simulations.sh` skips the
finished gem5 simulations. `--dry-run` lists them and `--only <regex>` selects some.

RB_1024, RB_256 and NTX are simulated; the other systems are plotted from the paper values
(`figures/<fig>/paper_*.csv`), and BF-like uses the RB_1024 result above 252 B.

## RTL synthesis and analysis (Table II)

`hardware/` contains the NTX RTL and the scripts that generate Table II (logic area and power) and
check that NTX meets timing at 2.0 GHz. Yosys synthesizes the RTL with the ASAP7 library, and OpenROAD
analyzes timing and power with the switching activity in `hardware/prebuilt/`. It needs 2 CPU cores,
20 GB of memory and 11 GB of disk.

```bash
docker load -i hardware/ntx-rtl.tar                                # image ntx-rtl
NTX_IMAGE=ntx-rtl ./scripts/docker_run.sh hardware/run_table2.sh   # about 1 hour
```

`run_table2.sh` synthesizes the RTL (15 minutes), then analyzes timing and power in parallel. Output:
`hardware/results/table2.txt` (Table II and whether timing is met at 2.0 GHz) and `table2.csv`. With
`--prebuilt`, it uses the shipped netlist instead of synthesizing the RTL.
