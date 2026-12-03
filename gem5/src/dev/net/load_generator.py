from m5.params import *
from m5.SimObject import SimObject
from m5.objects.Ethernet import EtherInt


class LoadGenerator(SimObject):
    type = 'LoadGenerator'
    cxx_header = "dev/net/load_generator.hh"
    cxx_class = 'gem5::LoadGenerator'

    interface = EtherInt("interface")
    start_tick =  Param.Tick(1,"Tick at whcih to start loadgenerator")
    stop_tick = Param.Tick(1, "Tick at which to stop loadgenerator")
    packet_size = Param.Int(64,"Packet size in bytes")
    packet_rate = Param.UInt64(100,"Number of packets per second to send")
    loadgen_id = Param.Int(0, "For match NIC")
    burst_width = Param.Tick(1, "Width of a packet burst in picoseconds")
    burst_gap = Param.Tick(1, "Time of gap between bursts in picoseconds")
    mode = Param.String("Increment", "LoadgenMode")
    nicmem_enable = Param.Bool(False, "Use queue-based latency measurement instead of timestamp-in-packet")

    # Reduce-scatter iteration latency measurement
    rs_dataset_size = Param.UInt64(0, "Reduce-scatter dataset size in bytes (0 = disabled)")
    rs_warmup_packets = Param.UInt64(1024, "Number of warmup packets before measurement starts")

    # Piecewise-constant rate schedule (Static mode only, empty = disabled)
    rate_schedule_durations = VectorParam.UInt64([], "Per-segment durations in ns (empty = schedule disabled)")
    rate_schedule_rates = VectorParam.UInt64([], "Per-segment packet rates in pps (0 = pause sending)")
    rate_schedule_repeat = Param.Bool(False, "Cycle through the schedule repeatedly (ON/OFF burst)")

    # Fixed-interval TX/RX timeline log (0 = disabled)
    stats_interval_ns = Param.UInt64(0, "Period of [LOG_LOADGEN_TL] throughput log in ns (0 = disabled)")