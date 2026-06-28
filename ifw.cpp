//
//  xagyl.cpp
//  XagylFilterWheel
//
//  Created by Rodolphe Pineau on 26/10/16.
//  Copyright © 2016 RTI-Zone. All rights reserved.
//

#include "ifw.h"

CIFW::CIFW()
{
    m_bIsConnected = false;
    m_nCurentFilterSlot = -1;
    m_nTargetFilterSlot = 0;
    m_nNbSlot = 0;
    m_pSerx = NULL;
    m_bMoving = false;
    m_bFilterNameLoaded = false;
    m_bHomeOnConnect = false;
    
#ifdef PLUGIN_DEBUG
#if defined(SB_WIN_BUILD)
    m_sLogfilePath = getenv("HOMEDRIVE");
    m_sLogfilePath += getenv("HOMEPATH");
    m_sLogfilePath += "\\IFWLog.txt";
#elif defined(SB_LINUX_BUILD)
    m_sLogfilePath = getenv("HOME");
    m_sLogfilePath += "/IFWLog.txt";
#elif defined(SB_MAC_BUILD)
    m_sLogfilePath = getenv("HOME");
    m_sLogfilePath += "/IFWLog.txt";
#endif
    m_sLogFile.open(m_sLogfilePath, std::ios::out |std::ios::trunc);
#endif
    
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2

	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Version " << std::fixed << std::setprecision(2) << PLUGIN_VERSION << " build " << __DATE__ << " " << __TIME__ << std::endl;
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Constructor Called." << std::endl;
    m_sLogFile.flush();
#endif
}

CIFW::~CIFW()
{

}

int CIFW::Connect(const char *szPort)
{
    int nErr = PLUGIN_OK;
    bool bHomingComplete = false;
    int timeout = 0;
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Trying to connect to port " << szPort<< std::endl;
    m_sLogFile.flush();
#endif

    if(!m_pSerx)
        return ERR_COMMNOLINK;
        
    // 9600 8N1
    if(m_pSerx->open(szPort, 19200, SerXInterface::B_NOPARITY, "-DTR_CONTROL 1") == 0)
        m_bIsConnected = true;
    else
        m_bIsConnected = false;

    if(!m_bIsConnected)
        return ERR_COMMNOLINK;
    
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Connected." << std::endl;
    m_sLogFile.flush();
#endif

    nErr = initComs();
    if(nErr) {
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
		m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Error initializing communications : " << nErr << std::endl;
        m_sLogFile.flush();
#endif
        m_pSerx->purgeTxRx();
        m_pSerx->close();
        m_bIsConnected = false;
        m_bMoving = false;
        return ERR_COMMNOLINK;
    }
    
    // if any of this fails we're not properly connected or there is a hardware issue.
    nErr = getFirmwareVersion(m_szFirmwareVersion, SERIAL_BUFFER_SIZE);
    if(nErr) {
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
		m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Error Getting Firmware : " << nErr << std::endl;
        m_sLogFile.flush();
#endif
        m_bIsConnected = false;
        m_bMoving = false;
        m_pSerx->close();
        return FIRMWARE_NOT_SUPPORTED;
    }

    
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Connected." << std::endl;
    m_sLogFile.flush();
#endif

	if(m_sFilterNames.size() == 0)
		nErr |=loadFilterNameFromWheel();

    if(m_bHomeOnConnect) {
        nErr = homeWheel();
        if(nErr) {
    #if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
			m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Error  homing filter wheel : " << nErr << std::endl;
            m_sLogFile.flush();
    #endif
            m_bIsConnected = false;
            m_bMoving = false;
            m_pSerx->close();
            return ERR_COMMNOLINK;
        }
        do {
            #if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
			m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] waiting for wheel to home." << std::endl;
            m_sLogFile.flush();
            #endif
            std::this_thread::sleep_for(std::chrono::milliseconds(1000)); // need to give time to the device to process the command
            isHomingComplete(bHomingComplete);
            timeout++;
            if(timeout>30) // 30 seconds is max , should never take that long.
                return ERR_COMMNOLINK;
        } while(!bHomingComplete);

#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
		m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Wheel is at home." << std::endl;
        m_sLogFile.flush();
    #endif
    }
    
    nErr = getCurrentSlot(m_nCurentFilterSlot);
    m_nTargetFilterSlot = m_nCurentFilterSlot;
    return nErr;
}



void CIFW::Disconnect()
{
	std::string sCmd;
	std::string sResp;

#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Called." << std::endl;
    m_sLogFile.flush();
#endif

    if(m_bIsConnected) {
		sCmd = "WEXITS\r\n";
		deviceCommand(sCmd, sResp);
        m_pSerx->purgeTxRx();
        m_pSerx->close();
    }
    m_bIsConnected = false;
    m_bMoving = false;
    
}


#pragma mark - communication functions

int CIFW::deviceCommand(const std::string sCmd, std::string &sResp, bool hasResponse , int nTimeout, char cEndOfResponse)
{
	int nErr = PLUGIN_OK;
	unsigned long  ulBytesWrite;
	std::string localResp;
	int nBytesWaiting;

	if(!m_bIsConnected)
		return ERR_COMMNOLINK;

	nErr = m_pSerx->bytesWaitingRx(nBytesWaiting);
	if(nBytesWaiting) {
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
		m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] [nBytesWaiting] calling purgeTxR"<< std::endl;
		m_sLogFile.flush();
#endif
		m_pSerx->purgeTxRx();
	}

#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Sending : '" << sCmd <<  "'" << std::endl;
	m_sLogFile.flush();
#endif
	nErr = m_pSerx->writeFile((void *)(sCmd.c_str()), sCmd.size(), ulBytesWrite);
	m_pSerx->flushTx();

	if(nErr){
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
		m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] writeFile error : " << nErr << std::endl;
		m_sLogFile.flush();
#endif
		return nErr;
	}

	if(hasResponse) {
		// read response
		nErr = readResponse(localResp, nTimeout, cEndOfResponse);
		if(nErr)
			return nErr;

		if(!localResp.size())
			return PLUGIN_BAD_CMD_RESPONSE;

		sResp = localResp.substr(1, localResp.size());

#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
		m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] response : " << sResp << std::endl;
		m_sLogFile.flush();
#endif
	}

	return nErr;
}

int CIFW::readResponse(std::string &sResp, int nTimeout, char cEndOfResponse)
{
	int nErr = PLUGIN_OK;
	char pszBuf[SERIAL_BUFFER_SIZE];
	unsigned long ulBytesRead = 0;
	unsigned long ulTotalBytesRead = 0;
	char *pszBufPtr;
	int nBytesWaiting = 0 ;
	int nbTimeouts = 0;

	sResp.clear();
	memset(pszBuf, 0, SERIAL_BUFFER_SIZE);
	pszBufPtr = pszBuf;

	do {
		nErr = m_pSerx->bytesWaitingRx(nBytesWaiting);
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 3
		m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] nBytesWaiting = " << nBytesWaiting << std::endl;
		m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] nBytesWaiting nErr = " << nErr << std::endl;
		m_sLogFile.flush();
#endif
		if(!nBytesWaiting) {
			nbTimeouts += MAX_READ_WAIT_TIMEOUT;
			if(nbTimeouts >= nTimeout) {
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 3
				m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] bytesWaitingRx timeout, no data for" << nbTimeouts <<" ms" << std::endl;
				m_sLogFile.flush();
#endif
				nErr = PLUGIN_RESP_TIMEOUT;
				break;
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(MAX_READ_WAIT_TIMEOUT));
			continue;
		}
		nbTimeouts = 0;
		if(ulTotalBytesRead + nBytesWaiting <= SERIAL_BUFFER_SIZE)
			nErr = m_pSerx->readFile(pszBufPtr, nBytesWaiting, ulBytesRead, nTimeout);
		else {
			nErr = ERR_RXTIMEOUT;
			break; // buffer is full.. there is a problem !!
		}
		if(nErr) {
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
			m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] readFile error." << std::endl;
			m_sLogFile.flush();
#endif
			return nErr;
		}

		if (ulBytesRead != nBytesWaiting) { // timeout
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
			m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] readFile Timeout Error." << std::endl;
			m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] readFile nBytesWaiting = " << nBytesWaiting << std::endl;
			m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] readFile ulBytesRead =" << ulBytesRead << std::endl;
			m_sLogFile.flush();
#endif
		}

		ulTotalBytesRead += ulBytesRead;
		pszBufPtr+=ulBytesRead;
	} while (ulTotalBytesRead < SERIAL_BUFFER_SIZE  && *(pszBufPtr-1) != cEndOfResponse);


#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] pszBuf = '" << pszBuf << "'" << std::endl;
	m_sLogFile.flush();
#endif


	if(!ulTotalBytesRead)
		nErr = PLUGIN_RESP_TIMEOUT; // we didn't get an answer.. so timeout
	else
		*(pszBufPtr-1) = 0; //remove the cEndOfResponse

	sResp.assign(pszBuf);
	return nErr;
}

int CIFW::readFilters(char *sResp, int respBufferLen, int &nbByteRead, int nTimeout, char cEndOfResponse)
{
	int nErr = PLUGIN_OK;
	char pszBuf[SERIAL_BUFFER_SIZE];
	unsigned long ulBytesRead = 0;
	unsigned long ulTotalBytesRead = 0;
	char *pszBufPtr;
	int nBytesWaiting = 0 ;
	int nbTimeouts = 0;


	memset(pszBuf, 0, SERIAL_BUFFER_SIZE);
	memset(sResp, 0, respBufferLen);

	pszBufPtr = pszBuf;

	do {
		nErr = m_pSerx->bytesWaitingRx(nBytesWaiting);
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 3
		m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] nBytesWaiting = " << nBytesWaiting << std::endl;
		m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] nBytesWaiting nErr = " << nErr << std::endl;
		m_sLogFile.flush();
#endif
		if(!nBytesWaiting) {
			nbTimeouts += MAX_READ_WAIT_TIMEOUT;
			if(nbTimeouts >= nTimeout) {
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 3
				m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] bytesWaitingRx timeout, no data for" << nbTimeouts <<" ms" << std::endl;
				m_sLogFile.flush();
#endif
				nErr = PLUGIN_RESP_TIMEOUT;
				break;
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(MAX_READ_WAIT_TIMEOUT));
			continue;
		}
		nbTimeouts = 0;
		if(ulTotalBytesRead + nBytesWaiting <= SERIAL_BUFFER_SIZE)
			nErr = m_pSerx->readFile(pszBufPtr, nBytesWaiting, ulBytesRead, nTimeout);
		else {
			nErr = ERR_RXTIMEOUT;
			break; // buffer is full.. there is a problem !!
		}
		if(nErr) {
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
			m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] readFile error." << std::endl;
			m_sLogFile.flush();
#endif
			return nErr;
		}

		if (ulBytesRead != nBytesWaiting) { // timeout
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
			m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] readFile Timeout Error." << std::endl;
			m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] readFile nBytesWaiting = " << nBytesWaiting << std::endl;
			m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] readFile ulBytesRead =" << ulBytesRead << std::endl;
			m_sLogFile.flush();
#endif
		}

		ulTotalBytesRead += ulBytesRead;
		pszBufPtr+=ulBytesRead;
	} while (ulTotalBytesRead < SERIAL_BUFFER_SIZE  && *(pszBufPtr-1) != cEndOfResponse);


#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] pszBuf = '" << pszBuf << "'" << std::endl;
	m_sLogFile.flush();
#endif


	if(!ulTotalBytesRead)
		nErr = PLUGIN_RESP_TIMEOUT; // we didn't get an answer.. so timeout
	else
		*(pszBufPtr-1) = 0; //remove the cEndOfResponse

	nbByteRead = int(ulTotalBytesRead);
	if( nbByteRead < respBufferLen) {
		memcpy(sResp, pszBuf, nbByteRead);
	}
	else {
		memcpy(sResp, pszBuf, respBufferLen-1);
	}
	sResp = pszBuf;
	return nErr;
}

int CIFW::initComs()
{
    int nErr = PLUGIN_OK;
	std::string sCmd;
	std::string sResp;

#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Called." << std::endl;
    m_sLogFile.flush();
#endif

    if(!m_bIsConnected) {
        return PLUGIN_NOT_CONNECTED;
    }

    m_bMoving = false;
	sCmd = "WSMODE\r\n";

	nErr = deviceCommand(sCmd, sResp, true, MAX_TIMEOUT*2);
    if(nErr) {
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
		m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Error Getting response from filterWheel :  : " << nErr << std::endl;
        m_sLogFile.flush();
#endif
        return nErr;
    }
    
    if(sResp[0] != '!') {
        nErr = PLUGIN_COMMAND_FAILED;
    }
    return nErr;

}

#pragma mark - Filter Wheel info commands

int CIFW::loadFilterNameFromWheel()
{
    int nErr = PLUGIN_OK;
	std::string sCmd;
	std::string sResp;
	std::string sNewFilter;
	char sFilter[SERIAL_BUFFER_SIZE];
	int nbByteRead;

    int i = 0;
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Called." << std::endl;
    m_sLogFile.flush();
#endif

    if(!m_bIsConnected) {
        return PLUGIN_NOT_CONNECTED;
    }

    if(m_bMoving) {
        return ERR_COMMANDINPROGRESS;
    }

    if(!m_nNbSlot)
        nErr = getModel(m_sModel);
	sCmd = "WREAD\r\n";

	nErr =  deviceCommand(sCmd, sResp, false);
    if(nErr) {
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
		m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Error Getting response from filterWheel : " << nErr << std::endl;
        m_sLogFile.flush();
#endif
        return nErr;
    }

    m_bFilterNameLoaded = true;
	readFilters(sFilter, SERIAL_BUFFER_SIZE, nbByteRead);

	m_nNbSlot = nbByteRead/8;
    // copy each name to the vector
	for(i=0; i<m_nNbSlot; i++) {
		sNewFilter = std::string(sFilter+(i*8),8);
		m_sFilterNames.push_back(sNewFilter);
    }
    return nErr;
}

int CIFW::saveFilterNameToWheel()
{
    int nErr = PLUGIN_OK;
	std::stringstream ssCmd;
	std::string sResp;
	char szCmd[SERIAL_BUFFER_SIZE];
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
    unsigned char cHexMessage[256];
#endif
    int nbBytes = 0;
    unsigned long ulBytesWrite;
    int i;

#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Called." << std::endl;
    m_sLogFile.flush();
#endif

    if(m_bMoving)
        return ERR_COMMANDINPROGRESS;

	ssCmd << "WLOAD" << m_cWheelID << "*";
	nErr =  deviceCommand(ssCmd.str(), sResp, false);

	memset(szCmd, 0, SERIAL_BUFFER_SIZE);
    for(i=0; i<m_nNbSlot; i++) {
        memcpy(szCmd+(i*8), m_sFilterNames[i].c_str() , (m_sFilterNames[i].size()>8?8:m_sFilterNames[i].size()));
    }
    nbBytes = (m_nNbSlot*8);

#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Saving filter name to filter wheel : nbBytes = " << nbBytes << std::endl;
    hexdump((unsigned char*)szCmd, cHexMessage, nbBytes, 256);
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Saving filter name data :" << std::endl << "=============" <<  std::endl << cHexMessage << std::endl << "=============" << std::endl;
    m_sLogFile.flush();
#endif
    // sends bytes one by one with 25ms inter char minimum as this writes to EEPROM
    for(i=0; i<nbBytes; i++ ) {
        nErr = m_pSerx->writeFile((void *)(szCmd+i), 1, ulBytesWrite);
        if(nErr) {
            return nErr;
        }
        m_pSerx->flushTx();
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }

    nErr = deviceCommand("\r\n", sResp);
    if(nErr) {
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
		m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Error saving filter name to filter wheel : " << nErr << std::endl;
        m_sLogFile.flush();
#endif
    }

    return nErr;
}


int CIFW::getFirmwareVersion(char *szVersion, int nStrMaxLen)
{
    int nErr = PLUGIN_OK;

#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Called." << std::endl;
    m_sLogFile.flush();
#endif

    if(!m_bIsConnected) {
        return PLUGIN_NOT_CONNECTED;
    }

    if(m_bMoving) {
        return ERR_COMMANDINPROGRESS;
    }

	if(!m_sModel.size()) {
		nErr = getModel(m_sModel);
	}
    strncpy(szVersion, m_sModel.c_str(), nStrMaxLen);

#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Firmware '" << szVersion << "'" << std::endl;
    m_sLogFile.flush();
#endif

    
    return nErr;
}

int CIFW::getModel(std::string &sModel)
{
	int nErr = PLUGIN_OK;
	std::string sCmd;
	std::string sResp;
	std::string sSize;

#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Called." << std::endl;
	m_sLogFile.flush();
#endif

	if(!m_bIsConnected) {
		return PLUGIN_NOT_CONNECTED;
	}

	if(m_bMoving) {
		return ERR_COMMANDINPROGRESS;
	}

	// get Wheel ID
	sCmd = "WIDENT\r\n";
	nErr = deviceCommand(sCmd, sResp);
	if(nErr) {
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
		m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Error Getting response from filterWheel : " << nErr << std::endl;
		m_sLogFile.flush();
#endif
		return nErr;
	}

	m_cWheelID = sResp[0];

	// we need to know the length of the data for the filters to properly identify the wheel size and slot numbers
	if(m_sFilterNames.size() == 0)
		loadFilterNameFromWheel();

	m_nNbSlot = int(m_sFilterNames.size());

    switch(m_cWheelID) {
        case 'A':
        case 'B':
            if(m_nNbSlot == 9)
                sSize = "3\"";
            else
                sSize = "2\"";

        case 'C':
        case 'D':
        case 'E':
            if(m_nNbSlot == 6)
                sSize = "3\"";
            else
                sSize = "2\"";
            break;
        case 'F':
        case 'G':
        case 'H':
            if(m_nNbSlot == 5)
                sSize = "3\"";
            else
                sSize = "2\"";
            break;
        case 'I':
        case 'J':
        case 'K':
            sSize = "2\"";
            break;
        default :
            sSize = "2\"";
            break;
    }

    sModel = std::string("IFW ") + sSize + std::string(" model ") + m_cWheelID + " " + std::to_string(m_nNbSlot) + " Slots";
    m_sModel.assign(sModel);
    
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Model '" << m_sModel << "'" << std::endl;
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Wheel ID  '" << m_cWheelID << "'"<< std::endl;
    m_sLogFile.flush();
#endif

    
    return nErr;
}

#pragma mark - Filter Wheel move commands

int CIFW::moveToFilterIndex(int nTargetPosition)
{
    int nErr = PLUGIN_OK;
	std::stringstream ssCmd;
	std::string sResp;

#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Called." << std::endl;
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] m_nCurentFilterSlot = " << m_nCurentFilterSlot << std::endl;
    m_sLogFile.flush();
#endif

    if(m_bMoving) {
        return ERR_COMMANDINPROGRESS;
    }

	ssCmd << "WGOTO" << nTargetPosition+1 << "\r\n";
	nErr = deviceCommand(ssCmd.str(), sResp);
    if(nErr) {
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
		m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Error Getting response from filterWheel : " << nErr << std::endl;
        m_sLogFile.flush();
#endif
        return nErr;
    }
    m_nTargetFilterSlot = nTargetPosition;
    m_bMoving = true;
    
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] m_nCurentFilterSlot = " << m_nCurentFilterSlot << std::endl;
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] m_nTargetFilterSlot = " << m_nTargetFilterSlot << std::endl;
    m_sLogFile.flush();
#endif

    return nErr;
}

int CIFW::isMoveToComplete(bool &bComplete)
{
    int nErr = PLUGIN_OK;
	std::string sCmd;
	std::string sResp;

#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Called." << std::endl;
    m_sLogFile.flush();
#endif

    bComplete = false;

    if(m_nCurentFilterSlot == m_nTargetFilterSlot) {
        bComplete = true;
        m_bMoving = false;
        return nErr;
    }
    
    if(!m_bMoving) {
        bComplete = true;
        return nErr;
    }

	nErr = readResponse(sResp, 250); // 250ms timeout
    if(nErr && nErr == PLUGIN_RESP_TIMEOUT)
        return PLUGIN_OK;   // still moving to selected slot
    else if(nErr) {
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
		m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Error Getting response from readResponse : " << nErr << std::endl;
        m_sLogFile.flush();
#endif
        return nErr;
    }

    if(sResp[0]=='*') {
        bComplete = true;
        m_nCurentFilterSlot = m_nTargetFilterSlot;
        m_bMoving = false;
    }

#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Done, nErr  = " << nErr << std::endl;
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] m_bMoving   = " << (m_bMoving?"Yes":"No") << std::endl;
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] bComplete   = " << (bComplete?"Yes":"No") << std::endl;
    m_sLogFile.flush();
#endif

    return nErr;
}

int CIFW::homeWheel(void)
{
    int nErr = PLUGIN_OK;
	std::string sCmd;
	std::string sResp;

#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Called." << std::endl;
    m_sLogFile.flush();
#endif

    if(!m_bIsConnected)
        return PLUGIN_NOT_CONNECTED;

	sCmd = "WHOME\r\n";
	nErr = deviceCommand(sCmd, sResp, false);
    if(nErr) {
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
		m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Error communicating filterWheel : " << nErr << std::endl;
        m_sLogFile.flush();
#endif
        return nErr;
    }
    m_bMoving = true;
    
    return nErr;

}

int CIFW::isHomingComplete(bool &bComplete)
{
    int nErr = PLUGIN_OK;
	std::string sCmd;
	std::string sResp;

    bComplete = false;

    #if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Called." << std::endl;
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] bComplete   = " << (bComplete?"Yes":"No") << std::endl;
    m_sLogFile.flush();
    #endif

    if(!m_bMoving) {
        bComplete = true;
        return nErr;
    }
    
	nErr = readResponse(sResp, 250); // 250ms timeout
    if(nErr && nErr == PLUGIN_RESP_TIMEOUT)
        return PLUGIN_OK;   // still moving to selected slot
    else if(nErr) {
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
		m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Error Getting response from readResponse : " << nErr << std::endl;
        m_sLogFile.flush();
#endif
        return nErr;
    }

    if(sResp[0]==m_cWheelID) {
        bComplete = true;
        m_bMoving = false;
    }

#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] nErr        = " << nErr << std::endl;
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] szResp      = " << sResp << std::endl;
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] m_bMoving   = " << (m_bMoving?"Yes":"No") << std::endl;
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] bComplete   = " << (bComplete?"Yes":"No") << std::endl;
    m_sLogFile.flush();
#endif

    return nErr;
}


#pragma mark - filters and device params functions
int CIFW::getFilterCount(int &nCount)
{
    nCount = m_nNbSlot;
    return PLUGIN_OK;
}


int CIFW::getCurrentSlot(int &nSlot)
{
    int nErr = PLUGIN_OK;
	std::string sCmd;
	std::string sResp;

#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Called." << std::endl;
    m_sLogFile.flush();
#endif

    if(m_bMoving) {
        nSlot = m_nCurentFilterSlot;
        return nErr;
    }
	sCmd = "WFILTR\r\n";
	nErr = deviceCommand(sCmd, sResp);
    if(nErr) {
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
		m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Error Getting response from filterWheel : " << nErr << std::endl;
        m_sLogFile.flush();
#endif
        return nErr;
    }

    nSlot = std::stoi(sResp) - 1;
    m_nCurentFilterSlot = nSlot;

#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] m_nCurentFilterSlot  = " << m_nCurentFilterSlot << std::endl;
    m_sLogFile.flush();
#endif

    
    return nErr;
}

int CIFW::getFilterName(const int nIndex, std::string &szName)
{
    int nErr = PLUGIN_OK;
    
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] Called." << std::endl;
    m_sLogFile.flush();
#endif

    if(!m_bFilterNameLoaded)
        szName = "Filter " + std::to_string(nIndex);
    else
        szName.assign(m_sFilterNames[nIndex]);
    szName = trim(szName," ");
    return nErr;
}

int CIFW::setFilterName(const int nIndex, std::string szName)
{
    int nErr = PLUGIN_OK;

	m_sFilterNames.at(nIndex) = szName;

#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] set filter " << nIndex << " name to '" << m_sFilterNames.at(nIndex) << "'" << std::endl;
    m_sLogFile.flush();
#endif
    
    return nErr;
}

void CIFW::setHomeOnConnect(const bool bEnable)
{
    m_bHomeOnConnect = bEnable;
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] m_bHomeOnConnect   = " << (m_bHomeOnConnect?"True":"False") << std::endl;
    m_sLogFile.flush();
#endif
}

bool CIFW::getHomeOnConnect()
{
#if defined PLUGIN_DEBUG && PLUGIN_DEBUG >= 2
	m_sLogFile << "[" << getTimeStamp() << "]" << "[" << __func__ << "] m_bHomeOnConnect   = " << (m_bHomeOnConnect?"True":"False") << std::endl;
    m_sLogFile.flush();
#endif

    return m_bHomeOnConnect;
}



std::string& CIFW::trim(std::string &str, const std::string& filter )
{
    return ltrim(rtrim(str, filter), filter);
}

std::string& CIFW::ltrim(std::string& str, const std::string& filter)
{
    str.erase(0, str.find_first_not_of(filter));
    return str;
}

std::string& CIFW::rtrim(std::string& str, const std::string& filter)
{
    str.erase(str.find_last_not_of(filter) + 1);
    return str;
}


void CIFW::hexdump(const unsigned char* pszInputBuffer, unsigned char* pszOutputBuffer, unsigned int nInputBufferSize, unsigned int nOutpuBufferSize)
{
    unsigned char *pszBuf = pszOutputBuffer;
    unsigned int nIdx=0;

    memset(pszOutputBuffer, 0, nOutpuBufferSize);
    for(nIdx=0; nIdx < nInputBufferSize && pszBuf < (pszOutputBuffer + nOutpuBufferSize -3); nIdx++){
        snprintf((char *)pszBuf,4,"%02X ", pszInputBuffer[nIdx]);
        pszBuf+=3;
    }
}

#ifdef PLUGIN_DEBUG
const std::string CIFW::getTimeStamp()
{
    time_t     now = time(0);
    struct tm  tstruct;
    char       buf[80];
    tstruct = *localtime(&now);
    std::strftime(buf, sizeof(buf), "%Y-%m-%d.%X", &tstruct);

    return buf;
}
#endif
