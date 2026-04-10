
import net
import utime
try:
    import sim
except ImportError:
    sim = None

try:
    import wifiScan as _wifi_scan
except ImportError:
    _wifi_scan = None


class LBS:
    """
    LBS (Location Based Service) 驱动
    基站扫描 (net.getCellInfo)；若固件支持 wifiScan，则在取基站时同步扫描周边 WiFi（MAC + RSSI）一并返回。
    """
    def __init__(self):
        pass

    def _get_mcc_mnc(self):
        """
        获取当前 SIM 卡的 MCC 和 MNC
        """
        mcc, mnc = 0, 0
        if sim:
            try:
                imsi = sim.getImsi()
                if imsi and len(imsi) >= 5:
                    mcc = int(imsi[:3])
                    # 中国移动/联通 MNC 2位，电信有时3位，通常取前3位判断
                    if mcc == 460:
                        mnc = int(imsi[3:5])
                    else:
                        mnc = int(imsi[3:6])
            except:
                pass
        return mcc, mnc

    def _parse_cell(self, cell, mcc, mnc):
        """
        解析单个基站元组为字典
        参考 test_lbs_capability.py 的映射逻辑
        """
        d = {
            "mcc": mcc, 
            "mnc": mnc, 
            "lac": 0,   # LAC/TAC
            "ci": 0,    # Cell ID
            "rssi": -999
        }
        
        # 元组结构适配 (rat, cid, tac, pci, arfcn, ..., rssi, ...)
        # 注意：不同模组/固件可能略有不同，这里基于 EG800Z 观察到的规律
        try:
            # cell[1] -> Cell ID (ECI / CID)
            if len(cell) >= 2 and isinstance(cell[1], int):
                d["ci"] = cell[1]
            
            # cell[2] -> TAC / LAC
            if len(cell) >= 3 and isinstance(cell[2], int):
                d["lac"] = cell[2]
                
            # RSSI: 倒数第一个负数
            for x in reversed(cell):
                if isinstance(x, int) and x < 0:
                    d["rssi"] = x
                    break
        except:
            pass
            
        return d

    def _scan_wifi_aps(self, max_aps=20):
        """
        同步扫描周边 WiFi，返回 [{"mac": str, "rssi": int}, ...]
        依赖 QuecPython wifiScan；失败或不受支持时返回空列表。
        """
        if _wifi_scan is None:
            return []
        out = []
        ret = -1
        try:
            if _wifi_scan.control(1) != 0:
                return []
            try:
                if _wifi_scan.setCfgParam(10, 1, max_aps, 0) != 0:
                    _wifi_scan.setCfgParam(10, 1, max_aps)
            except TypeError:
                _wifi_scan.setCfgParam(10, 1, max_aps)
            ret = _wifi_scan.start()
        except Exception:
            ret = -1
        finally:
            try:
                _wifi_scan.control(0)
            except Exception:
                pass
        if ret == -1 or not isinstance(ret, tuple) or len(ret) < 2:
            return []
        try:
            items = ret[1]
        except Exception:
            return []
        if not items:
            return []
        for it in items:
            if isinstance(it, (list, tuple)) and len(it) >= 2:
                mac, rssi = it[0], it[1]
                try:
                    out.append({"mac": str(mac), "rssi": int(rssi)})
                except Exception:
                    pass
        return out[:30]

    def get_location(self):
        """
        获取基站信息（及可选 WiFi 扫描结果）
        :return: (type, data)
                 type: "cell"
                 data: {"cell": [...], "wifi": [...]} ；无 wifiScan 时仍为仅基站列表 [...] 以保持兼容
        """
        # 回退到基站扫描 (Passive LBS)
        try:
            cells = net.getCellInfo()
            # 过滤无效数据
            valid_cells = []
            if cells:
                for item in cells:
                    if isinstance(item, tuple) and len(item) > 0:
                        valid_cells.append(item)
                    elif isinstance(item, list): # 有时是列表的列表
                         for sub in item:
                             if isinstance(sub, tuple):
                                 valid_cells.append(sub)
            
            if valid_cells:
                # 获取 MCC/MNC
                mcc, mnc = self._get_mcc_mnc()
                
                # 解析所有基站数据
                parsed_cells = []
                for cell in valid_cells[:10]: # 限制最大数量
                    parsed = self._parse_cell(cell, mcc, mnc)
                    # 只有当关键信息有效时才添加
                    # 注意：如果 MCC 为 0 (未获取到 IMSI)，我们可能仍希望上报，交给云端处理
                    if parsed["ci"] > 0:
                        parsed_cells.append(parsed)
                
                if parsed_cells:
                    unique_cells = []
                    seen = set()
                    for cell in parsed_cells:
                        key = (cell.get("mcc", 0), cell.get("mnc", 0), cell.get("lac", 0), cell.get("ci", 0))
                        if key in seen:
                            continue
                        seen.add(key)
                        unique_cells.append(cell)
                
                if unique_cells:
                    cells = unique_cells[:10]
                    if _wifi_scan is not None:
                        wifi_aps = self._scan_wifi_aps()
                        return "cell", {"cell": cells, "wifi": wifi_aps}
                    return "cell", cells

        except Exception as e:
            from utils.logger import log_error
            log_error("[LBS] net.getCellInfo failed: {}".format(e))

        return None, None
