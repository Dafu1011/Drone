"""Use a project-local compiled decoder while retaining legacy msgpack-rpc arguments."""
import sys
from pathlib import Path
vendor=Path(__file__).parent/'vendor'
if (vendor/'msgpack').exists():
    sys.path.insert(0,str(vendor))
    import msgpack
    _Packer,_Unpacker=msgpack.Packer,msgpack.Unpacker
    def Packer(*args,encoding=None,**kwargs):
        return _Packer(*args,**kwargs)
    def Unpacker(*args,encoding=None,**kwargs):
        kwargs.setdefault('raw',encoding is None)
        kwargs.setdefault('strict_map_key',False)
        kwargs.setdefault('max_buffer_size',512*1024*1024)
        return _Unpacker(*args,**kwargs)
    msgpack.Packer=Packer
    msgpack.Unpacker=Unpacker
