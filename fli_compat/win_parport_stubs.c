/* libfli's parallel-port code refers to port I/O that does not exist on x64.
 * Only USB cameras are used here, so these are never called. */
int _inp(unsigned short port) { (void)port; return 0; }
int _outp(unsigned short port, int value) { (void)port; return value; }
int outp(unsigned short port, int value) { (void)port; return value; }
int inp(unsigned short port) { (void)port; return 0; }
