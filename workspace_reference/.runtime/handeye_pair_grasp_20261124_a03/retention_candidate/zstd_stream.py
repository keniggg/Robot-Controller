"""One standard Zstandard frame via the installed public libzstd streaming API."""
import ctypes


class Buffer(ctypes.Structure):
    _fields_ = [('data', ctypes.c_void_p), ('size', ctypes.c_size_t), ('pos', ctypes.c_size_t)]


class Zstd:
    def __init__(self):
        self.lib = ctypes.CDLL('libzstd.so.1')
        pointer, size = ctypes.c_void_p, ctypes.c_size_t
        def signature(name, result, *args):
            function = getattr(self.lib, 'ZSTD_' + name)
            function.restype, function.argtypes = result, args
            return function
        self.version = signature('versionString', ctypes.c_char_p)().decode()
        self.error = signature('isError', ctypes.c_uint, size)
        self.reason = signature('getErrorName', ctypes.c_char_p, size)
        self.create_c = signature('createCStream', pointer)
        self.create_d = signature('createDStream', pointer)
        self.free_c = signature('freeCStream', size, pointer)
        self.free_d = signature('freeDStream', size, pointer)
        self.init_c = signature('initCStream', size, pointer, ctypes.c_int)
        self.init_d = signature('initDStream', size, pointer)
        buf = ctypes.POINTER(Buffer)
        self.run_c = signature('compressStream2', size, pointer, buf, buf, ctypes.c_int)
        self.run_d = signature('decompressStream', size, pointer, buf, buf)

    def checked(self, result):
        if self.error(result):
            raise ValueError('zstd: '+self.reason(result).decode())
        return result

    def transform(self, chunks, level=None):
        encode = level is not None
        ctx = self.create_c() if encode else self.create_d()
        if not ctx:
            raise MemoryError('zstd stream allocation failed')
        out_array = ctypes.create_string_buffer(128 * 1024)
        out_ptr = ctypes.cast(out_array, ctypes.c_void_p)
        try:
            self.checked(self.init_c(ctx, level) if encode else self.init_d(ctx))
            finished = False
            for chunk in chunks:
                if not chunk:
                    continue
                if finished:
                    raise ValueError('data after the single zstd frame')
                # The bytes object stays alive until libzstd consumes this input.
                source = Buffer(ctypes.cast(ctypes.c_char_p(chunk), ctypes.c_void_p), len(chunk), 0)
                while True:
                    dest = Buffer(out_ptr, len(out_array), 0)
                    if encode:
                        self.checked(self.run_c(ctx, ctypes.byref(dest), ctypes.byref(source), 0))
                    else:
                        result = self.checked(self.run_d(ctx, ctypes.byref(dest), ctypes.byref(source)))
                        if result == 0:
                            finished = True
                            if source.pos != source.size:
                                raise ValueError('data after the single zstd frame')
                    if dest.pos:
                        yield out_array.raw[:dest.pos]
                    if finished or (source.pos == source.size and (encode or dest.pos < dest.size)):
                        break
            if encode:
                empty = Buffer(None, 0, 0)
                while True:
                    dest = Buffer(out_ptr, len(out_array), 0)
                    left = self.checked(self.run_c(ctx, ctypes.byref(dest), ctypes.byref(empty), 2))
                    if dest.pos:
                        yield out_array.raw[:dest.pos]
                    if left == 0:
                        break
            elif not finished:
                raise ValueError('truncated zstd frame')
        finally:
            (self.free_c if encode else self.free_d)(ctx)
