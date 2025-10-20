import requests
import Tools.LogUtil as log


def get(url, timeout=0.5):
    try:
        re = requests.get(url, timeout=timeout)
        log.success(f"      【requests请求】{url}请求成功，CODE: {re.status_code}, re -> {re.json()}")
        return re
    except Exception as e:
        log.error(f"      【requests请求】{url}请求错误，错误{e}")
        return None


def get_pos(url):
    url = f"{url}/pos"
    re = get(url)
    if re and re.status_code == 200:
        json = re.json()
        return json
    else:
        return None


def get_pos_remote(url):
    url = f"{url}/ugvPos"
    re = get(url, timeout=1)
    if re and re.status_code == 200:
        json = re.json()
        return json
    else:
        return None


def get_height(url):
    url = f"{url}/height"
    re = get(url)
    if re and re.status_code == 200:
        json = re.json()
        return json["height"], json['time']
    else:
        return None

def get_yaw(url):
    url = f"{url}/orientation"
    re = get(url)
    if re and re.status_code == 200:
        json = re.json()
        return [json["orientation"], json['time']]
    else:
        return None

def get_ugv_yaw(url):
    url = f"{url}/ugvOrientation"
    re = get(url, timeout=1)
    if re and re.status_code == 200:
        json = re.json()
        return json["ugv_orientation"], json['time']
    else:
        return None, None


def get_ugv_height(url):
    url = f"{url}/ugvHeight"
    re = get(url, timeout=1)
    if re and re.status_code == 200:
        json = re.json()
        return json["height"], json['time']
    else:
        return None, None


def get_origin_pos(url):
    url = f"{url}/originPos"
    re = get(url)
    if re and re.status_code == 200:
        json = re.json()
        return json["latitude"]
    else:
        return None


def get_origin_height(url):
    url = f"{url}/originHeight"
    re = get(url)
    if re and re.status_code == 200:
        json = re.json()
        return json["height"]
    else:
        return None


def set_uav_control_input(url, vx, vy, vz, yaw):
    url = f"{url}/setUavControl?vx={vx}&vy={vy}&vz={vz}&yaw={yaw}"
    re = get(url)
    if re and re.status_code == 200:
        return True
    else:
        return False


def set_uav_control_input_cmd(url, cmd):
    url = f"{url}/setUavControlCmd?cmd={cmd}"
    re = get(url, timeout=0.5)
    if re and re.status_code == 200:
        return True
    else:
        return False


def check_depart(url):
    url = f"{url}/depart"
    re = get(url, timeout=1)
    if re and re.status_code == 200:
        return True
    elif re is None:
        return None
    else:
        return False

def check_dh(url):
    url = f"{url}/checkDH"
    re = get(url, timeout=1)
    if re is not None and re.status_code == 200:
        return re.json()
    else:
        return None



def check_emergency(url):
    url = f"{url}/emergencyStop"
    re = get(url, timeout=1)
    if re is not None and re.status_code == 200:
        return True
    else:
        return False

def get_lora_data(url, data_type):
    url = f"{url}/loraData?data_type={data_type}"
    re = get(url, timeout=0.5)
    if re is not None and re.status_code == 200:
        return re.json()['data']
    else:
        return None

def send_DH(url, d, h):
    url = f"{url}/setDH?D={d}&H={h}"
    re = get(url, timeout=2)
