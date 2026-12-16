// license:BSD-3-Clause
// Reused Dana USB packet-level printer function; ISP1763 endpoints are implemented in neo_isp1763.h.
// Manufacturer source: Philips ISP1161A1 Rev03, sections 11-13.
// No Linux or QEMU implementation code is incorporated.
#pragma once
#include "neo_usb_packets.h"
#include <array>
#include <algorithm>
#include <cstdint>
#include <cstring>

namespace neo_usb {
using byte=std::uint8_t;
using word=std::uint16_t;

// Explicitly attached downstream function. kind=1 printer, kind=2 diagnostic
// loopback (bulk, interrupt and ISO). This is never the Dana upstream identity.
struct usb_function {
    byte kind=0,address=0,configuration=0,pending_address=0;
    byte pending_configuration=0xff;
    byte control_direction=0,control_pending=0,control_stall=0,fault_status=0,fault_count=0;
    byte toggle_in[16]={},toggle_out[16]={},halt_in[16]={},halt_out[16]={};
    byte control[512]={},loopback[4][1024]={};
    word control_size=0,control_cursor=0,control_expected=0,loopback_size[4]={};
    std::uint32_t accepted_bytes=0,packets=0;

    void reset() {
        byte const attached=kind;
        *this=usb_function{};
        kind=attached;
    }
    static word le16(byte const *p) {return word(p[0]|(word(p[1])<<8));}
    void response(byte const *p,unsigned count,unsigned requested) {
        control_size=word(std::min({count,requested,unsigned(sizeof(control))}));
        std::copy_n(p,control_size,control);
    }
    void descriptor(word value,word requested) {
        byte const type=value>>8,index=byte(value);
        static constexpr byte device[]={18,1,0x10,1,0,0,0,64,0xff,0xff,0x61,0x11,0,1,1,2,0,1};
        static constexpr byte printer_config[]={
            9,2,32,0,1,1,0,0x80,25,9,4,0,0,2,7,1,2,0,
            7,5,1,2,64,0,0,7,5,0x82,2,64,0,0};
        static constexpr byte loop_config[]={
            9,2,60,0,1,1,0,0x80,25,9,4,0,0,6,0xff,0,0,0,
            7,5,1,2,64,0,0,7,5,0x81,2,64,0,0,
            7,5,2,3,8,0,1,7,5,0x82,3,8,0,1,
            7,5,3,1,0xff,3,1,7,5,0x83,1,0xff,3,1};
        if(type==1)response(device,sizeof(device),requested);
        else if(type==2) {
            if(kind==1)response(printer_config,sizeof(printer_config),requested);
            else response(loop_config,sizeof(loop_config),requested);
        } else if(type==3) {
            if(!index) {
                byte const languages[]={4,3,9,4};response(languages,4,requested);
            } else {
                char const *s=index==1?"NEO virtual printer":kind==1?"Virtual USB Printer":"USB packet loopback";
                unsigned const n=unsigned(std::strlen(s));
                control[0]=byte(2+2*n);control[1]=3;
                for(unsigned i=0;i<n;++i){control[2+2*i]=byte(s[i]);control[3+2*i]=0;}
                control_size=word(std::min(unsigned(control[0]),unsigned(requested)));
            }
        } else control_stall=1;
    }
    reply setup(byte const *data,word count) {
        if(count!=8)return {handshake::pid_error,0};
        control_direction=data[0]>>7;control_pending=1;control_stall=0;
        control_cursor=control_size=0;control_expected=le16(data+6);
        pending_address=address;pending_configuration=0xff;
        halt_in[0]=halt_out[0]=0;toggle_in[0]=toggle_out[0]=1;
        byte const request=data[1],recipient=data[0]&31,type=data[0]&0x60;
        word const value=le16(data+2),index=le16(data+4);
        if(type==0) {
            switch(request) {
            case 6:descriptor(value,control_expected);break;
            case 5:if(value>127)control_stall=1;else pending_address=byte(value);break;
            case 9:if(value>1)control_stall=1;else pending_configuration=byte(value);break;
            case 8:control[0]=configuration;control_size=word(std::min<unsigned>(1,control_expected));break;
            case 0:control[0]=recipient==2?((index&0x80)?halt_in[index&15]:halt_out[index&15]):0;
                control[1]=0;control_size=word(std::min<unsigned>(2,control_expected));break;
            case 1:case 3:
                if(recipient==2&&value==0) {
                    ((index&0x80)?halt_in[index&15]:halt_out[index&15])=request==3;
                    ((index&0x80)?toggle_in[index&15]:toggle_out[index&15])=0;
                } else control_stall=1;
                break;
            case 10:control[0]=0;control_size=word(std::min<unsigned>(1,control_expected));break;
            case 11:if(value)control_stall=1;break;
            default:control_stall=1;break;
            }
        } else if(type==0x20&&kind==1) {
            if(request==0) {
                static constexpr char id[]="MFG:NEO-emu;MDL:Virtual USB Printer;CMD:PCL,POSTSCRIPT;CLS:PRINTER;";
                unsigned const n=sizeof(id)-1;
                control[0]=byte((n+2)>>8);control[1]=byte(n+2);
                std::copy_n(reinterpret_cast<byte const *>(id),n,control+2);
                control_size=word(std::min<unsigned>(n+2,control_expected));
            } else if(request==1) {
                control[0]=0x18;control_size=word(std::min<unsigned>(1,control_expected));
            } else if(request==2) {
                std::fill_n(toggle_in,16,0);std::fill_n(toggle_out,16,0);
            } else control_stall=1;
        } else if(type==0x40&&kind==2&&request==0xf0) {fault_status=byte(value);fault_count=byte(index);}
        else control_stall=1;
        return {handshake::ack,8};
    }
    template<class Print>
    reply transfer(transaction const &tx,byte const *out,byte *in,word count,Print&& print) {
        ++packets;
        if(!kind||tx.address!=address)return {handshake::timeout,0};
        unsigned const ep=tx.endpoint;
        if(ep>15)return {handshake::stall,0};
        if(tx.direction==pid::setup) {
            if(ep||!out)return {handshake::stall,0};
            return setup(out,count);
        }
        if(ep==0) {
            if(control_stall)return {handshake::stall,0};
            if(!control_pending)return {handshake::nak,0};
            if(tx.direction==pid::in) {
                if(tx.toggle!=bool(toggle_in[0]))return {handshake::toggle_mismatch,0};
                word const n=word(std::min<unsigned>(count,control_size-control_cursor));
                if(n)std::copy_n(control+control_cursor,n,in);
                control_cursor+=n;toggle_in[0]^=1;
                if(!control_direction) {
                    address=pending_address;control_pending=0;
                    if(pending_configuration!=0xff){configuration=pending_configuration;
                        for(unsigned i=1;i<16;++i)toggle_in[i]=toggle_out[i]=halt_in[i]=halt_out[i]=0;}
                }
                return {handshake::ack,n};
            }
            if(tx.toggle!=bool(toggle_out[0]))return {handshake::ack,count};
            toggle_out[0]^=1;
            if(control_direction&&count==0)control_pending=0;
            return {handshake::ack,count};
        }
        if(!configuration)return {handshake::nak,0};
        if(fault_count){--fault_count;return {handshake(fault_status),0};}
        bool const input=tx.direction==pid::in;
        if((input?halt_in[ep]:halt_out[ep]))return {handshake::stall,0};
        if(kind==1&&(ep!=(input?2U:1U)||tx.isochronous))return {handshake::stall,0};
        if(kind==2&&(ep>3||tx.isochronous!=(ep==3)))return {handshake::stall,0};
        byte &toggle=input?toggle_in[ep]:toggle_out[ep];
        if(!tx.isochronous&&tx.toggle!=bool(toggle))
            return {input?handshake::toggle_mismatch:handshake::ack,input?word(0):count};
        byte *const channel=loopback[ep];
        word &available=loopback_size[ep];
        if(input) {
            if(!available)return {handshake::nak,0};
            word const n=std::min(count,available);
            std::copy_n(channel,n,in);
            std::move(channel+n,channel+available,channel);
            available-=n;
            if(!tx.isochronous)toggle^=1;
            return {handshake::ack,n};
        }
        if(kind==1) {
            for(unsigned i=0;i<count;++i)if(!print(out[i]))return {handshake::nak,0};
            accepted_bytes+=count;
        } else {
            if(available+count>1024)return {handshake::nak,0};
            std::copy_n(out,count,channel+available);available+=count;
        }
        if(!tx.isochronous)toggle^=1;
        return {handshake::ack,count};
    }
};
} // namespace neo_usb
