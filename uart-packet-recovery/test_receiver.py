from receiver import *
import random,json
from pathlib import Path

def reference_crc(data):
    value=0xffffffff
    for byte in data:
        value ^= byte
        for _ in range(8):
            value=(value>>1) ^ (0xedb88320 if value&1 else 0)
    return value ^ 0xffffffff

# Hand-worked independent COBS vectors (short-frame subset).
vectors=[(b'',b'\x01'),(b'\0',b'\x01\x01'),(b'\0\0',b'\x01\x01\x01'),(b'AB',b'\x03AB'),(b'A\0B',b'\x02A\x02B'),(b'A\0',b'\x02A\x01')]
for raw,encoded in vectors:
    assert encode(raw)==encoded
    assert decode(encoded)==raw
assert crc32(b'123456789')==reference_crc(b'123456789')==0xcbf43926
rng=random.Random(20261127)
roundtrips=0;splits=0
for n in range(65):
    for payload in [bytes(n),bytes([255])*n,bytes(range(n)),rng.randbytes(n)]:
        packet=frame(payload);raw=bytes([1,n])+payload
        assert int.from_bytes(decode(packet[:-1])[-4:],'little')==reference_crc(raw)
        assert len(packet)==n+8 and len(packet)<=72
        assert validate(packet[:-1])==payload
        roundtrips+=1
packet=frame(bytes(range(64)));good=frame(b'next');tail=frame(b'recovered')
stream=b'\0'+packet+good
for split in range(len(stream)+1):
    r=Receiver();out=r.feed(stream[:split],0)+r.feed(stream[split:],0.001)
    assert out==[bytes(range(64)),b'next'];splits+=1
r=Receiver();out=[]
for byte in stream:out+=r.feed(bytes([byte]),0)
assert out==[bytes(range(64)),b'next']
mutations=[]
for i in range(len(packet)):
 for bit in range(8):
  q=bytearray(packet);q[i]^=1<<bit;mutations.append(('bit',bytes(q)))
for i in range(len(packet)):
 mutations.append(('delete',packet[:i]+packet[i+1:]))
for i in range(len(packet)+1):
 for byte in (0,1,255):mutations.append(('insert',packet[:i]+bytes([byte])+packet[i:]))
for kind,q in mutations:
 r=Receiver();out=r.feed(b'\0'+q+good+tail,0)
 assert out[-1:]==[b'recovered'],(kind,out)
 assert all(p in [bytes(range(64)),b'next',b'recovered'] for p in out),(kind,out)
 assert len(r.buf)<=MAX_ENCODED
r=Receiver();assert r.feed(packet+good,0)==[b'next'] # first packet sacrificed at startup
r=Receiver();assert r.feed(b'\0\0\0'+good,0)==[b'next']
r=Receiver();assert r.feed(b'\0'+packet[:-1],0)==[];assert len(r.buf)==71
assert r.feed(b'\0',0.049)==[bytes(range(64))] # upper bound accepted before expiry
r=Receiver();r.feed(b'\0'+packet[:-1],0)
assert r.feed(b'\0'+good,0.05)==[b'next'] and r.errors['deadline']==1
r=Receiver();r.feed(b'\0\x05',0);r.feed(b'A',0.04)
assert r.feed(b'B',0.051)==[] and r.dropping and r.errors['deadline']==1
assert r.feed(b'\0'+good,0.052)==[b'next'] # activity did not refresh assembly deadline
r=Receiver();r.feed(b'\0'+b'x'*71,0);assert len(r.buf)==71
r.feed(b'x'*10000,0);assert len(r.buf)==0 and r.errors['oversize']==1
assert r.feed(b'\0'+good,0.01)==[b'next']
invalid=[]
for body in [bytes([2,1])+b'A',bytes([1,3])+b'A',bytes([1,65])+b'x'*65]:
 invalid.append(encode(body+crc32(body).to_bytes(4,'little')))
invalid += [b'\x05ABC',b'\0',b'',encode(b'abc'),encode(b'\x01\x01A'+b'\0'*4)]
for q in invalid:
 try:validate(q)
 except ValueError:pass
 else:raise AssertionError(q)
result={'status':'PASS','synthetic_only':True,'hand_worked_COBS_vectors':len(vectors),'independent_crc_reference':'bitwise reflected0xedb88320 plus123456789 check value','roundtrips_and_crc_checks':roundtrips,'maximum_frame_read_splits':splits,'wire_faults':dict(Counter(kind for kind,q in mutations)),'wire_fault_total':len(mutations),'invalid_format_cases':len(invalid),'bounds':{'max_raw':MAX_RAW,'max_encoded':MAX_ENCODED,'max_wire':72,'wire_ms_at_115200_8N1':72*10/115200*1000,'line_fraction_at_100Hz':72*10*100/115200},'limitations':'Synthetic selected cases; not exhaustive, hardware validation, CRC collision rate, security proof or real-time qualification.'}
Path(__file__).with_name('artifact-review.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
