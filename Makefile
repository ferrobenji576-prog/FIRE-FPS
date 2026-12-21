EE_BIN = main.elf
EE_OBJS = Src/main.o

GSKIT ?= $(PS2DEV)/gsKit

EE_CFLAGS += -O2 -G0 -Wall -Wextra
EE_INCS += -I$(GSKIT)/include
EE_LDFLAGS += -L$(GSKIT)/lib
EE_LIBS = -lgskit -ldmakit -lpad -lpatches -lm -lc -lkernel

.PHONY: all clean

all: $(EE_BIN)

$(EE_BIN): $(EE_OBJS)

clean:
	rm -f $(EE_BIN) $(EE_OBJS)

include $(PS2SDK)/samples/Makefile.pref
include $(PS2SDK)/samples/Makefile.eeglobal
