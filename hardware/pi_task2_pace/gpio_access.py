"""Request a single pair of RP1 line handles when direct open is denied."""
import os
import socket
import struct
import subprocess

# The short-lived helper imports only the isolated system Python library.
# Its only argument identifies the requesting process's local socket.
HELPER = r'''
from fcntl import ioctl
import glob, os, socket, struct, sys

def acquire():
    for name in sorted(glob.glob('/dev/gpiochip[0-9]*')):
        if not name[len('/dev/gpiochip'):].isdigit():
            continue
        with open(name,'rb',buffering=0) as chip:
            info = bytearray(68)
            ioctl(chip,0x8044B401,info)
            if info[32:64].split(b'\0')[0] != b'pinctrl-rp1':
                continue
            layout=struct.Struct('<64I32sQ264xI24xi')
            lines=[]
            for pin,flags in ((24,4|16|32),(23,8)):
                req=bytearray(layout.pack(pin,*([0]*63),b'task2-sonar',flags,1,0))
                ioctl(chip,0xC250B407,req)
                lines.append(layout.unpack(req)[-1])
            return lines
    raise SystemExit('STOP GPIO: pinctrl-rp1 not found')

with socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET) as client:
    addr=bytes.fromhex(sys.argv[1])
    if not addr.startswith(b'\0'):
        raise SystemExit('STOP GPIO: invalid local address')
    client.connect(addr)
    pid,uid,gid=struct.unpack('3i',client.getsockopt(socket.SOL_SOCKET,socket.SO_PEERCRED,12))
    if uid!=int(os.environ['SUDO_UID']):
        raise SystemExit('STOP GPIO: requester mismatch')
    try:
        lines=acquire()
        socket.send_fds(client,[b'RP1'],lines)
    except OSError as err:
        raise SystemExit('STOP GPIO: '+str(err))
'''


def request_lines(cleanup):
    print('GPIO access needed | sudo for RP1 pins 23/24 only | NO DRIVE',flush=True)
    with socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET) as server:
        server.bind('')
        server.listen(1)
        cmd=['/usr/bin/sudo','--','/usr/bin/python3','-I','-S','-B','-c',
             HELPER,server.getsockname().hex()]
        if subprocess.run(cmd).returncode:
            raise SystemExit('STOP GPIO: could not obtain both sonar lines. No drive.')
        server.settimeout(2.)
        with server.accept()[0] as peer:
            peer.settimeout(2.)
            _,uid,_=struct.unpack('3i',peer.getsockopt(socket.SOL_SOCKET,socket.SO_PEERCRED,12))
            if uid!=0:
                raise SystemExit('STOP GPIO: unexpected sender')
            data,fds,flags,_=socket.recv_fds(peer,8,2)
            for fd in fds:
                cleanup.callback(os.close,fd)
            if data!=b'RP1' or len(fds)!=2 or flags & (socket.MSG_CTRUNC|socket.MSG_TRUNC):
                raise SystemExit('STOP GPIO: incomplete sonar lines')
            for fd in fds:
                os.set_inheritable(fd,False)
    print('GPIO ready | RP1 23/24 | helper finished',flush=True)
    return tuple(fds)
