const TARGET_DEVICE_NAME = 'RPS';
const TARGET_SERVICE_UUID = '0000FFF0-0000-1000-8000-00805F9B34FB';

function clamp(value, min, max) {
  if (value < min) return min;
  if (value > max) return max;
  return value;
}

function getDeviceName(device) {
  return ((device && (device.name || device.localName)) || '').trim();
}

function normalizeUuid(uuid) {
  return (uuid || '').toUpperCase();
}

function cmpsToMpsText(cmps) {
  return (Number(cmps) / 100).toFixed(2);
}

function rotText(radps) { 
  return Number(radps).toFixed(1);
}

Page({
  data: {
    connected: false,
    isDiscovering: false,
    devices: [],
    deviceId: '',
    serviceId: '',
    characteristicId: '',
    notifyCharId: '',

    deviceState: 0,
    controllerAlive: false,
    controllerMode: 0,
    limitFault: false,
    uiStatus: '未连接',

    mode: 0,

    constMove: 30,
    varMove: 30,
    constMoveStr: '0.30',
    varMoveStr: '0.30',

    constRot: 2.0,
    constRotStr: '2.0',
    rotDir: 1,

    varRotMin: 2.0,
    varRotMax: 8.0,
    varRotMinStr: '2.0',
    varRotMaxStr: '8.0',
    varRotDir: 1,

    varPeriod: 20,
    varFreq: 5,
    varPeriodStr: '2.0',
    varFreqStr: '0.50'
  },

  onLoad() {
    this._deviceFoundHandler = this.handleDeviceFound.bind(this);
    this._bleValueChangeHandler = this.handleBLEValueChange.bind(this);
    this._connStateChangeHandler = this.handleBLEConnectionStateChange.bind(this);

    this._hbTimer = null;
    this._hbCheckTimer = null;
    this._lastHbSendSeq = 0;
    this._lastHbAckSeq = 0;
    this._lastStatusTs = 0;
    this._hbLostNotified = false;
    this._controllerOnlineOnce = false;

    wx.onBluetoothDeviceFound(this._deviceFoundHandler);
    wx.onBLECharacteristicValueChange(this._bleValueChangeHandler);
    wx.onBLEConnectionStateChange(this._connStateChangeHandler);
  },

  onUnload() {
    this.stopHeartbeat();

    try {
      wx.offBluetoothDeviceFound(this._deviceFoundHandler);
    } catch (e) {}

    try {
      wx.offBLECharacteristicValueChange(this._bleValueChangeHandler);
    } catch (e) {}

    try {
      wx.offBLEConnectionStateChange(this._connStateChangeHandler);
    } catch (e) {}

    if (this.data.isDiscovering) {
      wx.stopBluetoothDevicesDiscovery();
    }

    if (this.data.connected && this.data.deviceId) {
      wx.closeBLEConnection({ deviceId: this.data.deviceId });
    }
  },

  stopHeartbeat() {
    if (this._hbTimer) {
      clearInterval(this._hbTimer);
      this._hbTimer = null;
    }

    if (this._hbCheckTimer) {
      clearInterval(this._hbCheckTimer);
      this._hbCheckTimer = null;
    }
  },

  applyUiState(extra) {
    const merged = Object.assign({}, this.data, extra || {});
    let uiStatus = '未连接';

    if (!merged.connected) {
      uiStatus = '未连接';
    } else if (merged.controllerAlive && merged.deviceState === 1) {
      uiStatus = '正常运行';
    } else if (merged.controllerAlive) {
      uiStatus = '已连接';
    } else if (this._controllerOnlineOnce) {
      uiStatus = '离线';
    } else {
      uiStatus = '已连接';
    }

    this.setData(Object.assign({}, extra || {}, { uiStatus }));
  },

  resetControllerState() {
    this._lastHbSendSeq = 0;
    this._lastHbAckSeq = 0;
    this._lastStatusTs = 0;
    this._hbLostNotified = false;
    this._controllerOnlineOnce = false;

    this.applyUiState({
      controllerAlive: false,
      controllerMode: 0,
      limitFault: false,
      deviceState: 0
    });
  },

  handleBLEConnectionStateChange(res) {
    if (res.deviceId === this.data.deviceId && !res.connected) {
      this.stopHeartbeat();
      this.resetControllerState();
      this.applyUiState({
        connected: false,
        deviceId: '',
        serviceId: '',
        characteristicId: '',
        notifyCharId: ''
      });
      wx.showToast({ title: '蓝牙已断开', icon: 'error' });
    }
  },

  handleDeviceFound(res) {
    const newDevices = res.devices || [];
    const currentList = this.data.devices.slice();

    newDevices.forEach((newDev) => {
      const name = getDeviceName(newDev);
      if (name !== TARGET_DEVICE_NAME) return;

      const index = currentList.findIndex((d) => getDeviceName(d) === name);
      if (index === -1) {
        currentList.push(newDev);
      } else {
        const oldRssi = Number(currentList[index].RSSI !== undefined ? currentList[index].RSSI : -999);
        const newRssi = Number(newDev.RSSI !== undefined ? newDev.RSSI : -999);
        currentList[index] = newRssi >= oldRssi ?
          Object.assign({}, currentList[index], newDev) :
          Object.assign({}, newDev, currentList[index]);
      }
    });

    this.setData({ devices: currentList });
  },

  handleBLEValueChange(res) {
    if (res.deviceId !== this.data.deviceId) return;
    if (res.characteristicId !== this.data.notifyCharId) return;
    this.parseIncomingData(res.value);
  },

  toggleDiscovery() {
    if (this.data.connected) {
      this.stopHeartbeat();
      wx.closeBLEConnection({
        deviceId: this.data.deviceId,
        complete: () => {
          this.resetControllerState();
          this.applyUiState({
            connected: false,
            isDiscovering: false,
            devices: [],
            deviceId: '',
            serviceId: '',
            characteristicId: '',
            notifyCharId: ''
          });
        }
      });
      return;
    }

    if (this.data.isDiscovering) {
      this.stopDiscovery();
      return;
    }

    this.startDiscovery();
  },

  startDiscovery() {
    wx.openBluetoothAdapter({
      success: () => {
        this.setData({ isDiscovering: true, devices: [] });
        wx.startBluetoothDevicesDiscovery({
          allowDuplicatesKey: false,
          success: () => wx.showToast({ title: '扫描中...', icon: 'none' }),
          fail: () => {
            this.setData({ isDiscovering: false });
            wx.showToast({ title: '扫描启动失败', icon: 'error' });
          }
        });
      },
      fail: () => wx.showToast({ title: '请开启蓝牙', icon: 'none' })
    });
  },

  stopDiscovery() {
    wx.stopBluetoothDevicesDiscovery({
      complete: () => this.setData({ isDiscovering: false })
    });
  },

  onDeviceSelect(e) {
    const selectedId = e.currentTarget.dataset.id;
    if (!selectedId) return;

    this.stopDiscovery();
    wx.showLoading({ title: '连接中...' });
    this.connectDevice(selectedId);
  },

  connectDevice(deviceId) {
    wx.createBLEConnection({
      deviceId,
      timeout: 10000,
      success: () => {
        this.setData({ deviceId });
        this.getTargetService(deviceId);
      },
      fail: () => {
        wx.hideLoading();
        wx.showToast({ title: '连接失败', icon: 'error' });
      }
    });
  },

  getTargetService(deviceId) {
    wx.getBLEDeviceServices({
      deviceId,
      success: (res) => {
        const service = (res.services || []).find((s) => normalizeUuid(s.uuid) === TARGET_SERVICE_UUID);
        if (!service) {
          wx.hideLoading();
          wx.showToast({ title: '未找到FFF0服务', icon: 'error' });
          return;
        }

        this.getTargetCharacteristics(deviceId, service.uuid);
      },
      fail: () => {
        wx.hideLoading();
        wx.showToast({ title: '获取服务失败', icon: 'error' });
      }
    });
  },

  getTargetCharacteristics(deviceId, serviceId) {
    wx.getBLEDeviceCharacteristics({
      deviceId,
      serviceId,
      success: (res) => {
        let writeId = '';
        let notifyId = '';

        (res.characteristics || []).forEach((item) => {
          const uuid = item.uuid.toUpperCase();
          if (uuid.indexOf('FFF2') !== -1) writeId = item.uuid;
          if (uuid.indexOf('FFF1') !== -1) notifyId = item.uuid;
        });

        if (!writeId) {
          wx.hideLoading();
          wx.showToast({ title: '未找到FFF2写特征', icon: 'error' });
          return;
        }

        if (!notifyId) {
          wx.hideLoading();
          wx.showToast({ title: '未找到FFF1通知特征', icon: 'error' });
          return;
        }

        this.setData({
          serviceId,
          characteristicId: writeId,
          notifyCharId: notifyId,
          devices: [],
          connected: false,
          uiStatus: '未连接'
        });

        this.enableBLEDataReceive(deviceId, serviceId, notifyId);
      },
      fail: () => {
        wx.hideLoading();
        wx.showToast({ title: '获取特征值失败', icon: 'error' });
      }
    });
  },

  enableBLEDataReceive(deviceId, serviceId, notifyId) {
    wx.notifyBLECharacteristicValueChange({
      state: true,
      deviceId,
      serviceId,
      characteristicId: notifyId,
      success: () => {
        wx.hideLoading();
        this.applyUiState({ connected: true });
        this.resetControllerState();
        this.startHeartbeat();
        this.syncData();
        wx.showToast({ title: '连接成功', icon: 'success' });
      },
      fail: () => {
        wx.hideLoading();
        this.applyUiState({ connected: false });
        wx.showToast({ title: '开启通知失败', icon: 'error' });
      }
    });
  },

  startHeartbeat() {
    this.stopHeartbeat();
    this._lastHbSendSeq = 0;
    this._lastHbAckSeq = 0;
    this._lastStatusTs = Date.now();
    this._hbLostNotified = false;
    this.sendHeartbeat();

    this._hbTimer = setInterval(() => this.sendHeartbeat(), 200);
    this._hbCheckTimer = setInterval(() => {
      const now = Date.now();
      const noStatus = (now - this._lastStatusTs) > 1000;
      const seqLag = (this._lastHbSendSeq - this._lastHbAckSeq + 256) % 256;
      const controllerAlive = (!noStatus) && (seqLag <= 3);

      if (controllerAlive) this._controllerOnlineOnce = true;
      this.applyUiState({ controllerAlive });

      if (!controllerAlive) {
        this.applyUiState({ deviceState: 2 });
        if (!this._hbLostNotified && this.data.connected) {
          this._hbLostNotified = true;
          wx.showToast({ title: '控制器心跳丢失', icon: 'none' });
        }
      } else {
        this._hbLostNotified = false;
      }
    }, 300);
  },

  sendHeartbeat() {
    if (!this.data.connected) return;
    this._lastHbSendSeq = (this._lastHbSendSeq + 1) & 0xFF;
    this.sendProtocolFrame(0x7F, this._lastHbSendSeq, 0, 0, 0, true);
  },

  parseIncomingData(buffer) {
    const dataView = new DataView(buffer);
    const len = dataView.byteLength;
    if (len < 8) return;

    for (let i = 0; i <= len - 8; i++) {
      const head = dataView.getUint8(i + 0);
      const cmd = dataView.getUint8(i + 1);
      const state = dataView.getUint8(i + 2);
      const hbSeqEcho = dataView.getUint8(i + 3);
      const activeMode = dataView.getUint8(i + 4);
      const flags = dataView.getUint8(i + 5);
      const checksum = dataView.getUint8(i + 6);
      const tail = dataView.getUint8(i + 7);

      if (head !== 0xA5 || cmd !== 0x10 || tail !== 0x5A) continue;
      if (checksum !== ((0xA5 + 0x10 + state + hbSeqEcho + activeMode + flags) & 0xFF)) continue;

      this._lastStatusTs = Date.now();
      this._lastHbAckSeq = hbSeqEcho;
      this._hbLostNotified = false;
      if ((flags & 0x01) !== 0) this._controllerOnlineOnce = true;

      this.applyUiState({
        deviceState: state,
        controllerAlive: (flags & 0x01) !== 0,
        controllerMode: activeMode,
        limitFault: (flags & 0x02) !== 0
      });
      return;
    }
  },

  onModeChange(e) {
    this.setData({ mode: parseInt(e.detail.value, 10) });
    this.syncData();
  },

  toggleRotDir() {
    this.setData({ rotDir: this.data.rotDir * -1 });
    this.syncData();
  },

  toggleVarRotDir() {
    this.setData({ varRotDir: this.data.varRotDir * -1 });
    this.syncData();
  },

  onConstMoveChange(e) {
    const value = Number(e.detail.value);
    this.setData({ constMove: value, constMoveStr: cmpsToMpsText(value) });
    this.syncData();
  },

  onConstRotChange(e) {
    const value = Number(e.detail.value);
    this.setData({ constRot: value, constRotStr: rotText(value) });
    this.syncData();
  },

  onVarMoveChange(e) {
    const value = Number(e.detail.value);
    this.setData({ varMove: value, varMoveStr: cmpsToMpsText(value) });
    this.syncData();
  },

  onVarRotMinChange(e) {
    const value = Number(e.detail.value);
    this.setData({ varRotMin: value, varRotMinStr: rotText(value) });
    this.syncData();
  },

  onVarRotMaxChange(e) {
    const value = Number(e.detail.value);
    this.setData({ varRotMax: value, varRotMaxStr: rotText(value) });
    this.syncData();
  },

  onVarPeriodChanging(e) {
    const pVal = Number(e.detail.value);
    const t = pVal / 10;
    const f = 1 / t;
    this.setData({ varPeriodStr: t.toFixed(1), varFreqStr: f.toFixed(2) });
  },

  onVarFreqChanging(e) {
    const fVal = Number(e.detail.value);
    const f = fVal / 10;
    const t = 1 / f;
    this.setData({ varFreqStr: f.toFixed(1), varPeriodStr: t.toFixed(2) });
  },

  onVarPeriodChange(e) {
    const pVal = Number(e.detail.value);
    const t = pVal / 10;
    const f = 1 / t;
    let fVal = Math.round(f * 10);
    fVal = clamp(fVal, 1, 100);
    this.setData({ varPeriod: pVal, varFreq: fVal, varPeriodStr: t.toFixed(1), varFreqStr: f.toFixed(2) });
    this.syncData();
  },

  onVarFreqChange(e) {
    const fVal = Number(e.detail.value);
    const f = fVal / 10;
    const t = 1 / f;
    let pVal = Math.round(t * 10);
    pVal = clamp(pVal, 1, 100);
    this.setData({ varFreq: fVal, varPeriod: pVal, varFreqStr: f.toFixed(1), varPeriodStr: t.toFixed(2) });
    this.syncData();
  },

  syncData() {
    let d1 = 0;
    let d2 = 100;
    let d3 = 100;
    const d4 = this.data.varPeriod;

    if (this.data.mode === 1) {
      d1 = clamp(Math.round(this.data.constMove), 0, 255);
      d2 = clamp(Math.round(this.data.constRot * 10 * this.data.rotDir) + 100, 0, 255);
      d3 = 100;
    } else if (this.data.mode === 2) {
      d1 = clamp(Math.round(this.data.varMove), 0, 255);
      d2 = clamp(Math.round(this.data.varRotMin * 10 * this.data.varRotDir) + 100, 0, 255);
      d3 = clamp(Math.round(this.data.varRotMax * 10 * this.data.varRotDir) + 100, 0, 255);
    }

    this.sendDataPackage(this.data.mode, d1, d2, d3, d4);
  },

  sendCalibrate() {
    this.sendDataPackage(0x03, 0, 100, 100, 20);
    wx.showToast({ title: '校准指令已发送', icon: 'none' });
  },

  emergencyStop() {
    this.setData({
      mode: 0,
      constMove: 0,
      constMoveStr: '0.00',
      constRot: 2.0,
      constRotStr: '2.0',
      varMove: 0,
      varMoveStr: '0.00',
      varRotMin: 2.0,
      varRotMax: 8.0,
      varRotMinStr: '2.0',
      varRotMaxStr: '8.0'
    });

    this.sendDataPackage(0x00, 0, 100, 100, 20);
    wx.vibrateLong();
    wx.showToast({ title: '强制停机', icon: 'error' });
  },

  sendDataPackage(mode, d1, d2, d3, d4) {
    this.sendProtocolFrame(mode, d1, d2, d3, d4, false);
  },

  sendProtocolFrame(mode, d1, d2, d3, d4, silent) {
    if (!this.data.connected) return;
    if (!this.data.deviceId || !this.data.serviceId || !this.data.characteristicId) return;

    const buffer = new ArrayBuffer(8);
    const dataView = new DataView(buffer);
    dataView.setUint8(0, 0xA5);
    dataView.setUint8(1, mode);
    dataView.setUint8(2, clamp(d1, 0, 255));
    dataView.setUint8(3, clamp(d2, 0, 255));
    dataView.setUint8(4, clamp(d3, 0, 255));
    dataView.setUint8(5, clamp(d4, 0, 255));
    dataView.setUint8(6, (0xA5 + mode + d1 + d2 + d3 + d4) & 0xFF);
    dataView.setUint8(7, 0x5A);

    wx.writeBLECharacteristicValue({
      deviceId: this.data.deviceId,
      serviceId: this.data.serviceId,
      characteristicId: this.data.characteristicId,
      value: buffer,
      fail: () => {
        if (!silent) wx.showToast({ title: '发送失败', icon: 'error' });
      }
    });
  }
});
