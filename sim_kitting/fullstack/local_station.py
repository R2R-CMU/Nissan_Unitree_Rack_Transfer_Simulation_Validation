"""Present one shared factory simulation at the operator's existing loopback address."""
import asyncio
import ipaddress
from urllib.parse import urlsplit


def serve_local(port, station_url):
    remote=urlsplit(station_url)
    if remote.scheme!='http' or ipaddress.ip_address(remote.hostname) not in ipaddress.ip_network('100.64.0.0/10'):
        raise ValueError('The shared station must be a Tailscale IPv4 HTTP address.')

    async def copy(reader, writer):
        while data:=await reader.read(65536):
            writer.write(data)
            await writer.drain()

    async def forward(client, local):
        peer=None
        tasks=set()
        try:
            worker,peer=await asyncio.wait_for(asyncio.open_connection(remote.hostname,remote.port),5)
            tasks={asyncio.create_task(copy(client,peer)),asyncio.create_task(copy(worker,local))}
            done,_=await asyncio.wait(tasks,return_when=asyncio.FIRST_COMPLETED)
            for task in done:task.result()
        except (ConnectionError,TimeoutError,OSError):
            pass
        finally:
            for task in tasks:task.cancel()
            if tasks:await asyncio.gather(*tasks,return_exceptions=True)
            for writer in (peer,local):
                if writer:writer.close()

    async def run():
        server=await asyncio.start_server(forward,'127.0.0.1',port)
        async with server:await server.serve_forever()
    asyncio.run(run())
