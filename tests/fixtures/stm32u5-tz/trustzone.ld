SECTIONS {
  .s_vectors 0x0C000000 : { LONG(0x30030000); LONG(s_reset + 1); }
  .text.secure 0x0C000100 : { *(.text.secure) }
  .text.nsc 0x0C03F000 : { *(.text.nsc) }
  .ns_vectors 0x08040000 : { *(.ns_vectors) }
  .text.ns 0x08040100 : { *(.text.ns) }
}
