ip link set dev eth0 down
modprobe uio_pci_generic
dpdk-devbind.py -b uio_pci_generic 00:02.0
echo 2048 > /sys/kernel/mm/hugepages/hugepages-2048kB/nr_hugepages
#{ sleep 25; m5 checkpoint; } &
m5 checkpoint
dpdk-testpmd -l 0-5 -n 4 -- --nb-cores=4 --coremask=0x1E --forward-mode=macswap --txd=1024 --rxd=1024 --rxq=4 --txq=4 --forward-mode=touchfwd

#core mask for 4 cores
#  4 3 2 1 0
#0b1 1 1 1 0
#0x1E