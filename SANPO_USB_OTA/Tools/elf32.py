"""Minimal little-endian ELF32 reader for artifact checks, without dependencies."""
import struct
from pathlib import Path

class ELF32:
    def __init__(self, path):
        self.data=Path(path).read_bytes()
        if self.data[:6] != b'\x7fELF\x01\x01': raise ValueError('Expected ELF32 little endian')
        self.header=struct.unpack_from('<16sHHIIIIIHHHHHH',self.data)
        self.sections=[struct.unpack_from('<IIIIIIIIII',self.data,self.header[6]+i*self.header[11]) for i in range(self.header[12])]
        self.symbols={}
        for section in self.sections:
            if section[1] != 2: continue
            strings=self.sections[section[6]]
            names=self.data[strings[4]:strings[4]+strings[5]]
            for off in range(section[4],section[4]+section[5],section[9]):
                symbol=struct.unpack_from('<IIIBBH',self.data,off)
                name=names[symbol[0]:].split(b'\0',1)[0].decode('utf-8')
                if name: self.symbols[name]=symbol

    def symbol_bytes(self,name):
        _,address,size,_,_,index=self.symbols[name]
        section=self.sections[index]
        start=section[4]+address-section[3]
        return self.data[start:start+size]

    def segments(self):
        for i in range(self.header[10]):
            p=struct.unpack_from('<IIIIIIII',self.data,self.header[5]+i*self.header[9])
            if p[0]==1: yield p[2],self.data[p[1]:p[1]+p[4]],p[5]
