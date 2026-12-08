-- Optional observer for a supplied RAM bootstrap. No guest registers are changed.
if bootstrap_test then
 local machine=manager.machine;local cpu=machine.devices[':maincpu'];local m=cpu.spaces.program
 local taps={};local armed=false;local entered=false;local hook=false;local finished=false
 local function result(text)
  if finished then return end;finished=true
  local f=assert(io.open('result','w'));f:write(text..'\n');f:close();print(text)
 end
 emu.register_frame_done(function()
  if finished then return end
  if not armed then
   local f=io.open('ready','r');if not f then return end;f:close();armed=true
   taps[#taps+1]=m:install_read_tap(0x200,0x201,'bus_error_entry',function()
    if entered then return end;entered=true
    local sp=cpu.state.SP.value
    local f=assert(io.open('bus-frame.bin','wb'))
    for i=0,13 do f:write(string.char(m:read_u8(sp+i)))end;f:close()
    print(string.format('BUS FRAME SP=%x SR=%x savedPC=%x address=%x',sp,m:read_u16(sp+8),m:read_u32(sp+10),m:read_u32(sp+2)))
   end)
   taps[#taps+1]=m:install_read_tap(0x4cc860,0x4cc861,'original_usb_hook',function()
    if entered and m:read_u32(0x3ce)==0x4cc860 then
     assert(m:read_u8(0x4523)==1,'mode not set before original hook')
     assert((cpu.state.SR.value&0x8000)==0,'T not cleared at original hook')
     hook=true
    end
   end)
  end
  if hook then result('PASS actual bus-error entry, traced warm startup, mode=1 at original hook');return end
  local pc,sp=cpu.state.PC.value,cpu.state.SP.value
  if pc>=0x500000 or sp<0x1000 or sp>0x40000 then
   result(string.format('FAIL invalid PC/SP PC=%x SP=%x SR=%x vector9=%x budget=%x',pc,sp,cpu.state.SR.value,m:read_u32(0x24),m:read_u32(0x3d6)))
  end
 end)
end
