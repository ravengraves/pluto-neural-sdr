The ADI HDL source subset comes from analogdevicesinc/hdl commit `c9a501d87a420d2e28aa9d931557bdb4122f3c4f`. It includes the base Pluto project, required Tcl and Make infrastructure, IP cores and transitive dependencies. Original source headers and license files are retained in `adi-hdl/`.

The host C compiler uses the system libiio headers when installed. The fallback `iio.h` is the libiio 0.x interface header; the host still links the system libiio shared library.
