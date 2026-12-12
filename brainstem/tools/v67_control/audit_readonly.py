"""Independent passive CAN frame counter. No CAN transmit calls."""
import collections
import json
from pathlib import Path
import select
import socket
import struct
import sys
import time

def main(seconds):
    sockets={}; counts=collections.Counter(); suspicious=collections.Counter()
    for spi,ids in (("spi1.1",range(1,7)),("spi4.0",range(1,4)),("spi4.1",range(1,4))):
        names=list((Path("/sys/bus/spi/devices")/spi/"net").iterdir())
        if len(names)!=1:raise ValueError("unknown interface "+spi)
        s=socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW);s.bind((names[0].name,))
        sockets[s]=(spi,ids)
    print("Passive capture ready",flush=True)
    end=time.monotonic()+seconds
    try:
        while time.monotonic()<end:
            for s in select.select(list(sockets),[],[],max(0,end-time.monotonic()))[0]:
                addr=struct.unpack_from("=I",s.recv(16))[0]
                if addr>>29!=4:continue
                spi,ids=sockets[s];kind=(addr>>24)&31;dest=addr&255
                counts[spi]+=1
                if (dest in ids or dest==255) and kind in (1,3,4,6,7,18,22,23,25,26):
                    suspicious[(spi,kind)]+=1
    finally:
        for s in sockets:s.close()
    print(json.dumps({"duration_s":seconds,"frames":dict(counts),"actuation_or_write_frames":sum(suspicious.values()),
                      "by_bus_type":{str(k):v for k,v in suspicious.items()}}))
if __name__=="__main__":main(float(sys.argv[1]))
