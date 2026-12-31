"""Step history access, including an optional checked batch lookup."""
import numpy as np

MAX_RECORDS = 16384
FIELDS = ("first_clock", "last_clock", "start_position", "interval",
          "step_count", "add")


def map_times(t, convert, dtype, back=0.):
    """Keep the firmware clock conversion, but avoid per-sample NumPy math."""
    times = np.asarray(t, dtype=np.float64)
    out = np.empty(len(times), dtype=dtype)
    # Pass native doubles to the firmware. Limit temporary Python objects
    # to one short chunk even for long high-rate captures.
    for i in range(0, len(times), 2048):
        chunk = times[i:i+2048]
        if back:
            chunk = chunk - back
        out[i:i+len(chunk)] = np.fromiter(
            map(convert, chunk.tolist()), dtype, count=len(chunk))
    return out


def unpack(ffi, records, count):
    # The order and width of fields differ across firmware trees. Obtain
    # both from the same CFFI instance as the allocated array.
    struct = ffi.typeof(records).item
    types = dict(struct.fields)
    fields = [types[name] for name in FIELDS]
    formats = []
    for field in fields:
        name = field.type.cname
        width = ffi.sizeof(field.type)
        if (field.type.kind != "primitive" or width not in (4, 8)
                or name in ("float", "double", "long double")):
            raise ValueError("unsupported step history format")
        formats.append(("u" if name.startswith("u") else "i") + str(width))
    stride = ffi.sizeof(struct)
    dtype = np.dtype(dict(names=FIELDS, formats=formats, itemsize=stride,
                          offsets=[field.offset for field in fields]))
    view = np.frombuffer(ffi.buffer(records), dtype=dtype, count=count)
    return np.column_stack([view[k][::-1].astype(np.int64, copy=False)
                            for k in FIELDS])


def lookup(st, t, convention):
    if convention != "last-edge" or len(t) < 3:
        return None
    stepper = st.stepper
    try:
        ffi = st.ffi
        convert = stepper.get_mcu().print_time_to_clock
        clocks = map_times(t, convert, np.int64)
        if clocks[0] <= 0 or clocks[-1] <= clocks[0]:
            return None
        # extract_old has exclusive endpoints. Never use a full buffer:
        # older packets might have been silently omitted.
        records, count = stepper.dump_steps(
            MAX_RECORDS, int(clocks[0])-1, int(clocks[-1])+1)
        if not 0 < count < MAX_RECORDS:
            return None
        rows = unpack(ffi, records, count)
        out = np.empty(len(t), dtype=np.float64)
        failed = st.plib.phase_history_batch(
            ffi.from_buffer("int64_t[]", rows), count,
            ffi.from_buffer("int64_t[]", clocks),
            ffi.from_buffer("double[]", out), len(t))
        if failed:
            return None
        # Check both boundaries and interior samples using the actual
        # firmware API. Older history may already have expired.
        for i in (0, len(t)//4, len(t)//2, 3*len(t)//4, -1):
            if out[i] != stepper.get_past_mcu_position(t[i]):
                return None
        return out
    except (AttributeError, IndexError, KeyError, TypeError, ValueError,
            OverflowError, BufferError, NotImplementedError):
        return None
