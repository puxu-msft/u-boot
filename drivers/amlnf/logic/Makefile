
include $(TOPDIR)/config.mk

LIB	:= $(obj)libamlnf_logic.o

$(obj)/libamlnf_logic.o:
	@mkdir -p $(dir $@) && cp ./libamlnf_logic_150311.z $@

#########################################################################

include $(SRCTREE)/rules.mk

sinclude $(obj).depend

#########################################################################
