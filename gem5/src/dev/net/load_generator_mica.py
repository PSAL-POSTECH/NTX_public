from m5.params import *
from m5.SimObject import SimObject
from m5.objects.Ethernet import EtherInt


class LoadGeneratorMica(SimObject):
    type = 'LoadGeneratorMica'
    cxx_header = "dev/net/load_generator_mica.hh"
    cxx_class = 'gem5::LoadGeneratorMica'

    interface = EtherInt("interface")
    loadgen_id = Param.Int(0, "For match NIC")
    start_tick = Param.Tick(1, "Tick at which to start loadgenerator")
    stop_tick = Param.Tick(1, "Tick at which to stop loadgenerator")
    replay_mode = Param.String("ConstThroughput",
        "ConstThroughput/ReplayAndAdjustThroughput")
    packet_rate = Param.Int(1, "Target packet rate (pps)")
    increment_interval = Param.Int(1,
        "Rate increment for ReplayAndAdjustThroughput mode")

    # MICA-specific parameters
    num_partitions = Param.Int(1, "Number of partitions (= number of cores)")
    key_length = Param.Int(128, "Key size in bytes")
    value_length = Param.Int(1024, "Value size in bytes")
    num_items = Param.Int(1048576, "Key range (0 ~ num_items-1)")
    get_ratio = Param.Float(0.95, "GET ratio (0.0 ~ 1.0)")
    zipf_theta = Param.Float(0.0, "Zipf distribution parameter (0=uniform)")
    max_packets = Param.Int(5000000, "Maximum number of packets to send (0=unlimited)")
