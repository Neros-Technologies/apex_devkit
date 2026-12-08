/*
******************************************************************************
**  Linker script for STM32H533RETx — 512 Kbytes FLASH and 272 Kbytes RAM
**  (SRAM1 128K + SRAM2 80K + SRAM3 64K, contiguous from 0x20000000).
**
**  Adapted from the devkit's STM32G071XX_FLASH.ld: same lld-compatible section
**  layout and workarounds (single-pass MEMORY ordering, NOLOAD heap/stack, GOT/
**  tdata folded into .data so objcopy -O binary does not zero-fill FLASH); only
**  the MEMORY sizes change for the H533.
**
**  Target      : STMicroelectronics STM32H533RE (NUCLEO-H533RE)
**  Distribution: The file is distributed "as is," without any warranty
**                of any kind.
**
**  Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
*****************************************************************************
*/

/* Entry Point */
ENTRY(Reset_Handler)

/* Specify the memory areas (must precede any reference to RAM/FLASH;
   lld is single-pass and stricter than binutils ld about ordering). */
MEMORY
{
RAM (xrw)      : ORIGIN = 0x20000000, LENGTH = 272K
FLASH (rx)      : ORIGIN = 0x8000000, LENGTH = 512K
}

/* Highest address of the user mode stack */
_estack = ORIGIN(RAM) + LENGTH(RAM);    /* end of RAM */
/* Generate a link error if heap and stack don't fit into RAM */
_Min_Heap_Size = 0x200;      /* required amount of heap  */
/* 8 KB, not the 1 KB the G0/G4 scripts reserve: on those cores the figure is
   only a link-time check and the stack silently grows into free RAM, but the
   M33 startup loads _sstack into MSPLIM, making it a hard limit — a deep
   REPL/printf path (`status`) overran 1 KB and HardFaulted with STKOF. */
_Min_Stack_Size = 0x2000; /* required amount of stack */
/* Lowest address of the main stack (MSPLIM). */
_sstack = _estack - _Min_Stack_Size;

/* Define output sections */
SECTIONS
{
  /* The startup code goes first into FLASH */
  .isr_vector :
  {
    . = ALIGN(4);
    KEEP(*(.isr_vector)) /* Startup code */
    . = ALIGN(4);
  } >FLASH

  /* The program code and other data goes into FLASH */
  .text :
  {
    . = ALIGN(4);
    *(.text)           /* .text sections (code) */
    *(.text*)          /* .text* sections (code) */
    *(.glue_7)         /* glue arm to thumb code */
    *(.glue_7t)        /* glue thumb to arm code */
    *(.eh_frame)

    KEEP (*(.init))
    KEEP (*(.fini))

    . = ALIGN(4);
    _etext = .;        /* define a global symbols at end of code */
  } >FLASH

  /* Constant data goes into FLASH */
  .rodata :
  {
    . = ALIGN(4);
    *(.rodata)         /* .rodata sections (constants, strings, etc.) */
    *(.rodata*)        /* .rodata* sections (constants, strings, etc.) */
    . = ALIGN(4);
  } >FLASH

  /* The (READONLY) attribute on these sections is a binutils-only syntax;
     lld doesn't accept it but groups read-only sections correctly without
     it based on content. */
  .ARM.extab :
  {
    . = ALIGN(4);
    *(.ARM.extab* .gnu.linkonce.armextab.*)
    . = ALIGN(4);
  } >FLASH

  .ARM :
  {
    . = ALIGN(4);
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
    . = ALIGN(4);
  } >FLASH

  .preinit_array :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN (__preinit_array_start = .);
    KEEP (*(.preinit_array*))
    PROVIDE_HIDDEN (__preinit_array_end = .);
    . = ALIGN(4);
  } >FLASH

  .init_array :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN (__init_array_start = .);
    KEEP (*(SORT(.init_array.*)))
    KEEP (*(.init_array*))
    PROVIDE_HIDDEN (__init_array_end = .);
    . = ALIGN(4);
  } >FLASH

  .fini_array :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN (__fini_array_start = .);
    KEEP (*(SORT(.fini_array.*)))
    KEEP (*(.fini_array*))
    PROVIDE_HIDDEN (__fini_array_end = .);
    . = ALIGN(4);
  } >FLASH

  /* used by the startup to initialize data */
  _sidata = LOADADDR(.data);

  /* Initialized data sections goes into RAM, load LMA copy after code */
  .data :
  {
    . = ALIGN(4);
    _sdata = .;        /* create a global symbol at data start */
    *(.data)           /* .data sections */
    *(.data*)          /* .data* sections */
    *(.RamFunc)        /* .RamFunc sections */
    *(.RamFunc*)       /* .RamFunc* sections */
    /* lld emits .got/.tdata as separate auto-placed sections that default
       to LMA=VMA (RAM) without an explicit `AT>` clause, which makes
       `objcopy -O binary` zero-fill the FLASH-to-RAM gap. Folding them into
       .data forces them to share .data's LMA=FLASH. */
    *(.got)
    *(.got.plt)
    *(.tdata)
    *(.tdata.*)

    . = ALIGN(4);
    _edata = .;        /* define a global symbol at data end */
  } >RAM AT> FLASH


  /* Uninitialized data section */
  . = ALIGN(4);
  .bss :
  {
    /* This is used by the startup in order to initialize the .bss secion */
    _sbss = .;         /* define a global symbol at bss start */
    __bss_start__ = _sbss;
    *(.bss)
    *(.bss*)
    *(COMMON)

    . = ALIGN(4);
    _ebss = .;         /* define a global symbol at bss end */
    __bss_end__ = _ebss;
  } >RAM

  /* User_heap_stack section, used to check that there is enough RAM left.
     (NOLOAD) keeps lld from materializing the heap+stack reservation as
     PROGBITS. binutils ld treats it as NOBITS implicitly; lld needs the
     explicit attribute. */
  ._user_heap_stack (NOLOAD) :
  {
    . = ALIGN(8);
    PROVIDE ( end = . );
    PROVIDE ( _end = . );
    . = . + _Min_Heap_Size;
    . = . + _Min_Stack_Size;
    . = ALIGN(8);
  } >RAM



  /* Remove information from the standard libraries */
  /DISCARD/ :
  {
    libc.a ( * )
    libm.a ( * )
    libgcc.a ( * )
  }

}
