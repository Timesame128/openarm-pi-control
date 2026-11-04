"""Preserve typed SDK fault evidence; never clear errors or retry commands."""
FIELDS='ack_error bus_off error_frames error_passive error_warning last_write_errno rec restarted rx_overflow tec tx_overflow tx_timeout write_net_down write_no_buffer write_other writes_ok'.split()

def bus_status(arm):
    status=arm.get_bus_status()
    def value(name):
        v=getattr(status,name)
        return dict(count=int(v.count)) if hasattr(v,'count') else v
    return dict(healthy=bool(arm.is_bus_healthy()),**{name:value(name) for name in FIELDS})

class CANBusFault(ValueError):
    def __init__(self,phase,status):
        self.phase,self.status=phase,status
        super().__init__('CAN bus fault during '+phase+': '+repr(status))

def require_healthy(arm,phase):
    if not arm.is_bus_healthy():raise CANBusFault(phase,bus_status(arm))
