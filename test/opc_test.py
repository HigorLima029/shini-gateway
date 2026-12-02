import asyncio
from asyncua import Client, ua
async def main():
    async with Client("opc.tcp://127.0.0.1:4841") as c:
        ns = await c.get_namespace_index("urn:chenhsong:shini")
        for nid in ["Shini.Online","Shini.Estado","Shini.Acao.Standby","Shini.Parametros.TempoSuccao","Shini.Registradores.R14","Shini.LeiturasOk"]:
            print(nid, "=", await c.get_node(f"ns={ns};s={nid}").read_value())
        n = c.get_node(f"ns={ns};s=Shini.Parametros.TempoSuccao")
        try:
            await n.write_value(ua.DataValue(ua.Variant(99, ua.VariantType.UInt16))); print("ESCRITA ACEITA (ruim)")
        except Exception as e: print("escrita recusada:", type(e).__name__)
        try:
            await c.get_node(f"ns={ns};s=Shini").delete(); print("DELETE ACEITO (ruim)")
        except Exception as e: print("delete recusado:", type(e).__name__)
        print("TempoSuccao depois =", await n.read_value())
        await asyncio.sleep(2)
        print("LeiturasOk depois =", await c.get_node(f"ns={ns};s=Shini.LeiturasOk").read_value())
asyncio.run(main())
