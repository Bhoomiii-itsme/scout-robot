/* RVL depth decoder (Wilson 2017), as used by rtabmap's "DEPTHRVL" blobs. Build: gcc -O2 -shared -fPIC -o librvl.so rvl.c */
static const int *p; static int word, nib;
static int vle(void) {
  unsigned int n; int value = 0, bits = 29;
  do {
    if (!nib) { word = *p++; nib = 8; }
    n = word & 0xf0000000;
    value |= (n << 1) >> bits;
    word <<= 4; nib--; bits -= 3;
  } while (n & 0x80000000);
  return value;
}
int rvl_decode(const char *in, unsigned short *out, int npix) {
  p = (const int *)in; nib = 0;
  short cur, prev = 0; int left = npix;
  while (left > 0) {
    int z = vle(); left -= z; if (left < 0) return -1;
    for (; z; z--) *out++ = 0;
    int nz = vle(); left -= nz; if (left < 0) return -2;
    for (; nz; nz--) { int pos = vle(); int d = (pos >> 1) ^ -(pos & 1); cur = prev + d; *out++ = (unsigned short)cur; prev = cur; }
  }
  return 0;
}
