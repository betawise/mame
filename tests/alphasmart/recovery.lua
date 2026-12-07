-- Real SmallROM entry with native matrix inputs; DDRAM is the only screen oracle.
io.stdout:setvbuf('no')
if _G.recovery_test then return end
_G.recovery_test=true
local machine=manager.machine
local cpu=machine.devices[':maincpu'];local m=cpu.spaces.program
local phase,frame,index='start',0,1
local held={};local previous='';local release_frame=0;local stable=0
local function field(port,mask)
 for _,f in pairs(machine.ioport.ports[port].fields)do if f.mask==mask then return f end end
 error('missing native key')
end
local function screen()
 local rows={}
 for _,tag in ipairs({':ks0066_0',':ks0066_1'})do
  local d=emu.item(assert(machine.devices[tag].items['0/m_ddram']))
  for _,offset in ipairs({0,64})do
   local ascii={[0]='g',[1]='y',[2]='p',[3]='q'}
   rows[#rows+1]=d:read_block(offset,40):gsub('.',function(c)return ascii[c:byte()]or c end)
  end
 end
 return table.concat(rows,'\n')
end
local password={{':COL.10',8},{':COL.13',8},{':COL.15',128},{':COL.0',8},{':COL.10',8}}
local function release()
 for _,f in ipairs(held)do f:clear_value()end;held={}
end
emu.register_frame_done(function()
 frame=frame+1
 local ok,err=pcall(function()
  local quit=io.open('exit','r');if quit then quit:close();machine:exit();return end
  assert(frame<3000,'recovery deadline')
  if phase=='start' then
   if normal_boot then phase='normal';return end
   for _,k in ipairs({{':COL.0',64},{':COL.2',64},{':COL.3',128},{':COL.14',64}})do
    local f=field(k[1],k[2]);f:set_value(1);held[#held+1]=f
   end
   phase='chord';machine:soft_reset();return
  end
  local text=screen()
  if text~=previous then print('LCD '..text);previous=text;stable=0 else stable=stable+1 end
  if phase=='normal' and stable>=3 and text:find('lithium backup battery',1,true) then
   local f=field(':COL.15',1);f:set_value(1);held={f};phase='confirm';release_frame=frame+8
  end
  if phase=='confirm' and frame>=release_frame then release();phase='normal';stable=0 end
  if phase=='normal' and stable>=3 and text:find('Press the enter',1,true) then
   local f=field(':COL.9',64);f:set_value(1);held={f};phase='enter';release_frame=frame+8
  end
  if phase=='enter' and frame>=release_frame then release();phase='normal';stable=0 end
  if phase=='normal' and (text:find('Select a SmartApplet',1,true) or text:find('Attach an Updater cable.',1,true)) then
   local f=assert(io.open('ready','w'));f:write('main ROM ready\n');f:close();phase='usb'
  end
  if phase=='chord' and text:find('Enter Small ROM Password:',1,true) then
   release();phase='password';release_frame=frame;print('PASS boot chord; all four keys released')
  end
  if phase=='password' and frame>release_frame+2 then
   local k=password[index];local f=field(k[1],k[2]);f:set_value(1);held={f};phase='key'
  end
  if phase=='key' then
   local _,stars=text:gsub('%*','')
   if stars>=index or text:find('Small ROM Updater:',1,true) then
    release();index=index+1;release_frame=frame;phase=index<=#password and 'password' or 'wait'
   end
  end
  if phase=='wait' and text:find('Small ROM Updater:',1,true) and text:find('Waiting for USB',1,true) then
   local f=assert(io.open('ready','w'));f:write('SmallROM ready\n');f:close();phase='usb'
   print('PASS recovery password; waiting for USB')
  end
  if phase=='usb' and frame%50==0 then
   print(string.format('WAIT PC=%x PE_DIR=%02x PE_DATA=%02x PE_SEL=%02x PF_DIR=%02x PF_DATA=%02x PF_SEL=%02x',cpu.state.PC.value,m:read_u8(0xfffff420),m:read_u8(0xfffff421),m:read_u8(0xfffff423),m:read_u8(0xfffff428),m:read_u8(0xfffff429),m:read_u8(0xfffff42b)))
  end
 end)
 if not ok then print('FAIL '..tostring(err));release();machine:exit()end
end)
