EE_BIN = main.elf
EE_OBJS = Src/main.o
EE_CFLAGS += -O2 -Wall
EE_LIBS = -lgskit -ldmakit -lpad -lpatches -lm -lc -lkernel

EE_INCS += -I$(PS2SDK)/ports/include
EE_LDFLAGS += -L$(PS2SDK)/ports/lib

ifdef GSKIT
EE_INCS += -I$(GSKIT)/include
EE_LDFLAGS += -L$(GSKIT)/lib
endif

all: $(EE_BIN)

clean:
	rm -f $(EE_BIN) $(EE_OBJS)

include $(PS2SDK)/samples/Makefile.pref
include $(PS2SDK)/samples/Makefile.eeglobal
