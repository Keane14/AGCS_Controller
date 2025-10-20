import threading


def start_threads(thread_list):
    re = []
    for thread in thread_list:
        re.append(threading.Thread(target=thread))
        re[-1].start()
    return re