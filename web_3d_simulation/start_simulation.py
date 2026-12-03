"""
Local HTTP Server & Direct Browser Launcher for 3D Underground Mining Simulator.
Launches browser directly without triggering Windows 'Default Apps' Settings dialogs.
"""

import os
import sys
import subprocess
import http.server
import socketserver

PORT = 8080
DIRECTORY = os.path.dirname(os.path.abspath(__file__))

class Handler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=DIRECTORY, **kwargs)

    def log_message(self, format, *args):
        pass

def find_open_port(start_port=8080, max_attempts=20):
    import socket
    for port in range(start_port, start_port + max_attempts):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            if s.connect_ex(('localhost', port)) != 0:
                return port
    return start_port

def launch_browser_silently(url):
    """
    Launches Chrome or Edge directly to avoid Windows Settings 'Default Apps' popups.
    """
    chrome_paths = [
        r"C:\Program Files\Google\Chrome\Application\chrome.exe",
        r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe",
        os.path.expandvars(r"%LOCALAPPDATA%\Google\Chrome\Application\chrome.exe")
    ]
    edge_paths = [
        r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
        r"C:\Program Files\Microsoft\Edge\Application\msedge.exe"
    ]

    for p in chrome_paths:
        if os.path.isfile(p):
            subprocess.Popen([p, url], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return

    for p in edge_paths:
        if os.path.isfile(p):
            subprocess.Popen([p, url], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return

    # Fallback to Windows shell start
    if sys.platform == 'win32':
        os.system(f'start "" "{url}"')
    else:
        import webbrowser
        webbrowser.open(url)

if __name__ == '__main__':
    port = find_open_port(PORT)
    url = f"http://localhost:{port}/index.html"
    
    print("=" * 66)
    print("  AUTONOMOUS UNDERGROUND MINING TOOL AUTOMATION CONSOLE")
    print(f"  Live at: {url}")
    print("  Press Ctrl+C to terminate.")
    print("=" * 66)
    
    launch_browser_silently(url)
    
    try:
        with socketserver.TCPServer(("", port), Handler) as httpd:
            httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nSimulator stopped.")
        sys.exit(0)
