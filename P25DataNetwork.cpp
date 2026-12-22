// SPDX-License-Identifier: GPL-2.0-or-later
#include "P25DataNetwork.h"
#if defined(USE_P25)
#include <cstring>
#if defined(_WIN32)
#include <winsock2.h>
static bool again() { return WSAGetLastError()==WSAEWOULDBLOCK; }
#else
#include <sys/socket.h>
#include <sys/select.h>
#include <netinet/in.h>
#include <fcntl.h>
#include <cerrno>
#include <unistd.h>
static bool again() { return errno==EAGAIN || errno==EWOULDBLOCK || errno==EINTR || errno==EINPROGRESS; }
#endif
#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif
namespace {
void put(std::vector<unsigned char>& b, uint32_t v) {
	for (int i=24; i>=0; i-=8) b.push_back((v>>i)&255U);
}
uint32_t get(const unsigned char* p) {
	return uint32_t(p[0])<<24 | uint32_t(p[1])<<16 | uint32_t(p[2])<<8 | p[3];
}
}
CP25DataNetwork::~CP25DataNetwork() { closeLink(); }

void CP25DataNetwork::closeLink()
{
	if (m_fd!=-1) {
#if defined(_WIN32)
		::closesocket(m_fd);
#else
		::close(m_fd);
#endif
	}
	m_fd=-1;
	m_connected=false;
	m_in.clear();
	m_out.clear();
	m_delay=2000U;
	m_idle=0;
}

void CP25DataNetwork::configure(unsigned int port, unsigned int node)
{
	closeLink();
	m_port=port;
	m_node=node;
	m_delay=0;
}

bool CP25DataNetwork::clock(unsigned int ms)
{
	if (!m_port || m_port>65535U) return false;
	if (m_delay>ms) { m_delay-=ms; return false; }
	m_delay=0;
	if (m_fd==-1) {
		m_fd=::socket(AF_INET, SOCK_STREAM, 0);
		if (m_fd==-1) { closeLink(); return false; }
#if defined(_WIN32)
		u_long one=1;
		if (::ioctlsocket(m_fd,FIONBIO,&one)!=0) { closeLink(); return false; }
#else
		if (::fcntl(m_fd,F_SETFL,O_NONBLOCK)<0 || m_fd>=FD_SETSIZE) { closeLink(); return false; }
#ifdef SO_NOSIGPIPE
		int one=1;
		::setsockopt(m_fd,SOL_SOCKET,SO_NOSIGPIPE,&one,sizeof(one));
#endif
#endif
		sockaddr_in a={};
		a.sin_family=AF_INET;
		a.sin_port=htons(m_port);
		a.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
		if (::connect(m_fd,reinterpret_cast<sockaddr*>(&a),sizeof(a))<0 && !again()) closeLink();
		return false;
	}
	m_idle+=ms;
	if (m_idle>30000U) { closeLink(); return false; }
	if (!m_connected) {
		fd_set w,e;
		FD_ZERO(&w); FD_SET(m_fd,&w); e=w;
		timeval tv={};
		int n=::select(int(m_fd+1),nullptr,&w,&e,&tv);
		if (!n) return false;
		int err=0;
#if defined(_WIN32)
		int len=sizeof(err);
#else
		socklen_t len=sizeof(err);
#endif
		if (n<0 || FD_ISSET(m_fd,&e) || ::getsockopt(m_fd,SOL_SOCKET,SO_ERROR,reinterpret_cast<char*>(&err),&len) || err) {
			closeLink(); return false;
		}
		m_connected=true;
		write(HELLO,m_node);
		return true;
	}
	if (!m_out.empty()) {
		int n=::send(m_fd,reinterpret_cast<const char*>(m_out.data()),int(m_out.size()),MSG_NOSIGNAL);
		if (n>0) m_out.erase(m_out.begin(),m_out.begin()+n);
		else if (!n || !again()) { closeLink(); return false; }
	}
	unsigned char b[2048];
	int n=::recv(m_fd,reinterpret_cast<char*>(b),sizeof(b),0);
	if (n>0 && m_in.size()+n<=16384U) {
		m_in.insert(m_in.end(),b,b+n);
		m_idle=0;
	} else if (n>=0 || !again()) closeLink();
	return false;
}

bool CP25DataNetwork::write(unsigned int op,unsigned int id,unsigned int session,unsigned int request,
	unsigned int ip,unsigned int flags,const unsigned char* data,unsigned int size)
{
	if (!m_connected || size>1024U) return false;
	if (m_out.size()+28U+size>65536U) { closeLink(); return false; }
	put(m_out,24U+size);
	put(m_out,0x50323544U);
	put(m_out,0x01000000U | (op<<16) | (flags<<8));
	put(m_out,id); put(m_out,session); put(m_out,request); put(m_out,ip);
	if (size) m_out.insert(m_out.end(),data,data+size);
	return true;
}

bool CP25DataNetwork::read(Frame& f)
{
	if (m_in.size()<4U) return false;
	const auto* b=m_in.data();
	unsigned int len=get(b);
	if (len<24U || len>1048U) { closeLink(); return false; }
	if (m_in.size()<len+4U) return false;
	if (get(b+4)!=0x50323544U || b[8]!=1U || b[11]) { closeLink(); return false; }
	f.op=b[9]; f.flags=b[10]; f.id=get(b+12); f.session=get(b+16); f.request=get(b+20); f.ip=get(b+24);
	f.data.assign(b+28,b+4+len);
	m_in.erase(m_in.begin(),m_in.begin()+4+len);
	return true;
}
#endif
