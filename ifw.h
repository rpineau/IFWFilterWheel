//
//  ifw.h
//  IFW FilterWheel
//
//  Created by Rodolphe Pineau on 2020/09/15.
//  Copyright © 2020 RTI-Zone. All rights reserved.
//

#ifndef __IFW_H_
#define __IFW_H_
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <ctype.h>
#include <memory.h>
#include <time.h>
#ifndef WIN32
#include <unistd.h>
#endif

#include <string>
#include <sstream>
#include <iostream>
#include <iomanip>
#include <fstream>
#include <thread>
#include <vector>

#include "../../licensedinterfaces/sberrorx.h"
#include "../../licensedinterfaces/serxinterface.h"
#include "../../licensedinterfaces/sleeperinterface.h"

#define PLUGIN_DEBUG 3

#define PLUGIN_VERSION      1.12

#define SERIAL_BUFFER_SIZE 256
#define LOG_BUFFER_SIZE 256

#define MAX_TIMEOUT 5000            	// in miliseconds
#define MAX_READ_WAIT_TIMEOUT 50 		// in miliseconds


enum IFWFilterWheelErrors { PLUGIN_OK=0, PLUGIN_NOT_CONNECTED, PLUGIN_CANT_CONNECT, PLUGIN_BAD_CMD_RESPONSE, PLUGIN_RESP_TIMEOUT, PLUGIN_COMMAND_FAILED};
enum IFWStatus {IDLE=0, MOVING};

class CIFW
{
public:
    CIFW();
    ~CIFW();

    int             Connect(const char *szPort);
    void            Disconnect(void);
    bool            IsConnected(void) { return m_bIsConnected; };

    void            SetSerxPointer(SerXInterface *p) { m_pSerx = p; };

    // filter wheel communication
	int             deviceCommand(const std::string sCmd, std::string &sResp, bool hasResponse = true, int nTimeout = MAX_TIMEOUT, char cEndOfResponse = '\r');
	int             readResponse(std::string &sResp, int nTimeout = MAX_TIMEOUT, char cEndOfResponse = '\r');
	int             readFilters(char *sResp, int respBufferLen, int &nbByteRead, int nTimeout = MAX_TIMEOUT, char cEndOfResponse = '\r');

    // Filter Wheel commands
    int             getFirmwareVersion(char *szVersion, int nStrMaxLen);

    int             moveToFilterIndex(int nTargetPosition);
    int             isMoveToComplete(bool &bComplete);
    int             isHomingComplete(bool &bComplete);
    
    int             getFilterCount(int &nCount);
    int             getCurrentSlot(int &nSlot);
    int             getModel(std::string &szModel);
    
    int             getFilterName(const int nIndex, std::string &szName);
    int             setFilterName(const int nIndex, std::string szName);

    void            setHomeOnConnect(const bool bEnable);
    bool            getHomeOnConnect();

    int             loadFilterNameFromWheel();
    int             saveFilterNameToWheel();
    int             homeWheel(void);

protected:
    int             initComs(void);

    SerXInterface   *m_pSerx;
    bool            m_bIsConnected;
    char            m_szFirmwareVersion[SERIAL_BUFFER_SIZE];

    std::string     m_sModel;
    int             m_nCurentFilterSlot;
    int             m_nTargetFilterSlot;
    
    int             m_nNbSlot;
    bool            m_bMoving;
    char            m_cWheelID;
	std::vector<std::string>	m_sFilterNames;

    bool            m_bFilterNameLoaded;
    bool            m_bHomeOnConnect;
    
    
    std::string&    trim(std::string &str, const std::string &filter );
    std::string&    ltrim(std::string &str, const std::string &filter);
    std::string&    rtrim(std::string &str, const std::string &filter);

    void            hexdump(const unsigned char* pszInputBuffer, unsigned char* pszOutputBuffer, unsigned int nInputBufferSize, unsigned int nOutpuBufferSize);
    
#ifdef PLUGIN_DEBUG
    const std::string getTimeStamp();
    std::ofstream m_sLogFile;
    std::string m_sLogfilePath;
#endif

};
#endif /* __IFW_H_ */
