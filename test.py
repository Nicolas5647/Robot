def findObject(rootnode, cond):
    # parcourir avec cond comme selecteur renvoye une list d'object
    if cond(rootnode):
        return rootnode
    if len(rootnode.objects) == 0:
        return []
    else:
        for node in rootnode.children:
            if cond(node):
                
        return node


def disable(rootnode, name: str):
    for node in rootnode.children:
        if hasattr(node, name):
            for sec_node in rootnode[name]:
                sec_node.enable.value = False
