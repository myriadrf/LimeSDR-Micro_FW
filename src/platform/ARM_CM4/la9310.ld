/* SPDX-License-Identifier: BSD-3-Clause */

/*
 * Copyright 2017-2024 NXP
 */

OUTPUT_FORMAT("elf32-littlearm", "elf32-littlearm", "elf32-littlearm")
OUTPUT_ARCH(arm)

/* Entry Point */
ENTRY(m4_reset_handler)

STACK_SIZE = 4K;
HEAP_SIZE = 2K;

/* Specify the memory areas */
MEMORY
{
  fw_image   (R)  : ORIGIN = 0x0, LENGTH = 128K
  /* TCML is 32bit accessible, 128K. Its top 20K are split off for the legacy host interface, so that the memory
     usage report shows what the firmware uses instead of the end of that interface. */
  m_tcml    (RWX) : ORIGIN = 0x1F800000, LENGTH = 0x1B000
  m_tcml_hif (RW) : ORIGIN = 0x1F81B000, LENGTH = 0x5000

  /* TCMU is 64bit accessible */
  m_dtcm    (RW)  : ORIGIN = 0x20000000, LENGTH = 64K
}

/* Define output sections */
SECTIONS
{
  .firmware_header :
  {
    KEEP(*(.romboot_header));
    KEEP(*(.firmware_metadata));
  } AT > fw_image

  .text :
  {
    __executable_start = .;
    . = ALIGN(0x100); /* isr_vector must be aligned to a power of two boundary, with the minimum alignment being 128 bytes (or 0x80 bytes) */
    KEEP(*(.isr_vector))
    KEEP(*(.init))
    KEEP(*(.fini))

    *(.text)
    *(.text*)
    *(.rodata)
    *(.rodata*)
    *(.glue_7)
    *(.glue_7t)
    *(.eh_frame)
  } > m_tcml AT > fw_image

  /* The loader copies the image to TCML as one block, so every loaded section must sit at the same offset in the
     image as in TCML: ALIGN_WITH_INPUT pads the image (LMA) together with the section's alignment in TCML (VMA). */
  .ARM.extab : ALIGN_WITH_INPUT
  {
    *(.ARM.extab* .gnu.linkonce.armextab.*)
  } > m_tcml AT > fw_image

  .ARM : ALIGN_WITH_INPUT
  {
    *(.ARM.exidx*)
  } > m_tcml AT > fw_image

 .ctors :
  {
    __CTOR_LIST__ = .;
    /* gcc uses crtbegin.o to find the start of
       the constructors, so we make sure it is
       first.  Because this is a wildcard, it
       doesn't matter if the user does not
       actually link against crtbegin.o; the
       linker won't look for a file to match a
       wildcard.  The wildcard also means that it
       doesn't matter which directory crtbegin.o
       is in.  */
    KEEP (*crtbegin.o(.ctors))
    KEEP (*crtbegin?.o(.ctors))
    /* We don't want to include the .ctor section from
       from the crtend.o file until after the sorted ctors.
       The .ctor section from the crtend file contains the
       end of ctors marker and it must be last */
    KEEP (*(EXCLUDE_FILE(*crtend?.o *crtend.o) .ctors))
    KEEP (*(SORT(.ctors.*)))
    KEEP (*(.ctors))
    __CTOR_END__ = .;
  } > m_tcml AT > fw_image

  .dtors : ALIGN_WITH_INPUT
  {
    __DTOR_LIST__ = .;
    KEEP (*crtbegin.o(.dtors))
    KEEP (*crtbegin?.o(.dtors))
    KEEP (*(EXCLUDE_FILE(*crtend?.o *crtend.o) .dtors))
    KEEP (*(SORT(.dtors.*)))
    KEEP (*(.dtors))
    __DTOR_END__ = .;
  } > m_tcml AT > fw_image

  .preinit_array : ALIGN_WITH_INPUT
  {
    PROVIDE_HIDDEN (__preinit_array_start = .);
    KEEP (*(.preinit_array*))
    PROVIDE_HIDDEN (__preinit_array_end = .);
  } > m_tcml AT > fw_image

  .init_array : ALIGN_WITH_INPUT
  {
    PROVIDE_HIDDEN (__init_array_start = .);
    KEEP (*(SORT(.init_array.*)))
    KEEP (*(.init_array*))
    PROVIDE_HIDDEN (__init_array_end = .);
  } > m_tcml AT > fw_image

  .fini_array : ALIGN_WITH_INPUT
  {
    PROVIDE_HIDDEN (__fini_array_start = .);
    KEEP (*(SORT(.fini_array.*)))
    KEEP (*(.fini_array*))
    PROVIDE_HIDDEN (__fini_array_end = .);
    __m_text_end = .;      /* create a global symbol at text end */
  } > m_tcml AT > fw_image

  __etext = .;    /* define a global symbol at end of code */

  .data : ALIGN_WITH_INPUT
  {
    . = ALIGN(4);
    __DATA_RAM = .;
    __data_start__ = .;      /* create a global symbol at data start */
    *(.data)                 /* .data sections */
    *(.data*)                /* .data* sections */
    KEEP(*(.jcr*))
    . = ALIGN(4);
    __data_end__ = .;        /* define a global symbol at data end */
    __executable_end = .;
  } > m_tcml AT > fw_image

  .ARM.attributes 0 : { *(.ARM.attributes) } > m_tcml AT > fw_image

  /* Uninitialized data section */
  .bss (NOLOAD) :
  {
    /* This is used by the startup in order to initialize the .bss section */
    . = ALIGN(4);
    __START_BSS = .;
    __bss_start__ = .;
    *(.bss)
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
    __bss_end__ = .;
    __END_BSS = .;
  } > m_tcml

  .heap (NOLOAD) :
  {
    . = ALIGN(8);
    __end__ = .;
    PROVIDE(end = .);
    __HeapBase = .;
    . += HEAP_SIZE;
    __HeapLimit = .;
  } > m_tcml

  .stack (NOLOAD) :
  {
    . = ALIGN(8);
    . += STACK_SIZE;
    __m_data_end = .;        /* define a global symbol at data end */
  } > m_tcml

  /* Legacy host interface, at the TCML address that software predating the host interface table expects
     (LA9310_LEGACY_HIF_OFFSET, include/la9310_host_if.h). NOLOAD, so the image doesn't grow to reach it. The m_tcml
     region ends where it starts, so TCML data can't overlap it. */
  .legacy_hif (NOLOAD) :
  {
    KEEP(*(.legacy_hif))
  } > m_tcml_hif
  ASSERT(ADDR(.legacy_hif) == ORIGIN(m_tcml) + 0x1B000, "legacy host interface moved")

   /* Initializes stack on the end of block */
  __StackTop   = __m_data_end;
  __StackLimit = __StackTop - STACK_SIZE;
  PROVIDE(__stack = __StackTop);

  /* DTCM Assignment */
  .hshake_rsvd :
  {
    __m_dtcm_start = .;      /* create a global symbol at data start */
  /* Reserved 256 bytes: Used by Bootrom during warm-reset and boot hand-shake */
  . += 0x100;
  } > m_dtcm

  .host_interface (NOLOAD):
  {
    *(.hif)
  } > m_dtcm

  ASSERT(__StackLimit >= __HeapLimit, "region m_data overflowed with stack and heap")

  PROVIDE_HIDDEN(__firmware_bin_size = __executable_end - __executable_start);
  PROVIDE_HIDDEN(__firmware_bin_src_offset = LOADADDR(.text) - ADDR(.firmware_header));
  PROVIDE_HIDDEN(__firmware_dest = ADDR(.text));
  PROVIDE_HIDDEN(__firmware_entry = m4_reset_handler);

  ASSERT((__firmware_dest >= 0x1F800000 && __firmware_dest <= 0x1F830000) , "Fw out of range")
  ASSERT((__firmware_entry >= 0x1F800000 && __firmware_entry <= 0x1F830000) , "Fw entry out of range")
}
