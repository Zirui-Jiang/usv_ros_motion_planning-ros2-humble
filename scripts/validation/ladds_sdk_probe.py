"""只检查 LaDDS SDK（1.0.5 及以后，不需要授权文件）的加载、建域能力。"""
import argparse
import ctypes
import json
import os
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--library', required=True)
    parser.add_argument('--create', action='store_true')
    parser.add_argument('--domain-id', type=int, default=231)
    parser.add_argument('--bind-ip', default='127.0.0.1')
    args = parser.parse_args()
    result = {'library': str(Path(args.library).resolve()), 'cwd': os.getcwd(),
              'domain_id': args.domain_id, 'bind_ip': args.bind_ip}
    dll_directory = None
    handle = 0
    try:
        if os.name == 'nt':
            dll_directory = os.add_dll_directory(str(Path(args.library).resolve().parent))
        sdk = ctypes.CDLL(args.library)
        sdk.LaDDS_GetVersion.argtypes = []
        sdk.LaDDS_GetVersion.restype = ctypes.c_char_p
        sdk.LaDDS_Create.argtypes = []
        sdk.LaDDS_Create.restype = ctypes.c_uint64
        sdk.LaDDS_SetTTL.argtypes = [ctypes.c_uint64, ctypes.c_uint8]
        sdk.LaDDS_SetTTL.restype = None
        sdk.LaDDS_SetBindIp.argtypes = [ctypes.c_uint64, ctypes.c_char_p]
        sdk.LaDDS_SetBindIp.restype = None
        sdk.LaDDS_Init.argtypes = [ctypes.c_uint64, ctypes.c_int]
        sdk.LaDDS_Init.restype = ctypes.c_int
        sdk.LaDDS_Destroy.argtypes = [ctypes.c_uint64]
        sdk.LaDDS_Destroy.restype = None
        result['version'] = sdk.LaDDS_GetVersion().decode('utf-8', errors='replace')
        result['loaded'] = True
        if args.create:
            # 1.0.5：无参创建句柄，TTL、绑定 IP 在 LaDDS_Init 入域之前设。
            handle = sdk.LaDDS_Create()
            if handle:
                sdk.LaDDS_SetTTL(handle, 1)
                if args.bind_ip:
                    sdk.LaDDS_SetBindIp(handle, args.bind_ip.encode())
            result['created'] = bool(handle) and bool(sdk.LaDDS_Init(handle, args.domain_id))
        else:
            result['created'] = None
    except (OSError, AttributeError) as exc:
        result.update(loaded=False, error=str(exc))
    finally:
        if handle:
            sdk.LaDDS_Destroy(handle)
        if dll_directory is not None:
            dll_directory.close()
    print(json.dumps(result, ensure_ascii=False), flush=True)
    return 0 if result.get('loaded') and (not args.create or result.get('created')) else 1


if __name__ == '__main__':
    raise SystemExit(main())
