"""The node groups of the page and its model view: descriptions.py GROUPS, completed for nodes it does not name.

GROUPS stays the authority: its names and memberships are kept exactly as written, so a group's name
never changes because the code changed. A node GROUPS does not name (a node added since the table was
last edited) is placed by its folder first, the way the code is laid out, then by its topics:

1. every grouped node of its package sits in one group: it joins that group;
2. the package's nodes are spread over several groups (av_behavior_cpp holds the planner, the MPC and
   the offline simulator): it joins the one of those groups it shares the most topics with, the first
   of them in GROUPS order on a tie;
3. no node of its package is grouped: it goes into a group named after the package, shared by every
   such node of that package.

Every placement is returned with its reason; build.py reports it as a gap to close in GROUPS and the
page shows it on the group's card, so an automatic placement never passes for a hand-made one.
"""


def _topics(entries):
    """Topic names of index.yaml publishes or subscribes entries ('/topic Type').

    @param entries the list from one index.yaml node (may be None)
    @return the set of topic names
    """
    return {e.split(' ', 1)[0] for e in entries or [] if e.startswith('/')}


def place(node_names, package_of, hand_groups, index_nodes):
    """Complete the hand groups with every node they do not name.

    @param node_names the nodes on the page, in page order
    @param package_of node -> package (the folder its code lives in, from extracted.json)
    @param hand_groups GROUPS: [(group, [node])], read only
    @param index_nodes index.yaml nodes: node -> {publishes, subscribes}, for the topic rule
    @return (groups, placed): groups is [(group, [node])] in GROUPS order with derived package
            groups after them and empty groups dropped; placed is node -> (group, reason) for every
            node placed automatically
    """
    present = set(node_names)
    groups = [(g, [n for n in names if n in present]) for g, names in hand_groups]
    group_of = {n: g for g, names in groups for n in names}
    order = [g for g, _ in groups]
    hand = {g: list(names) for g, names in groups}  # rules 1 and 2 look at the hand memberships only

    def io(n):
        nd = index_nodes.get(n) or {}
        return _topics(nd.get('publishes')), _topics(nd.get('subscribes'))

    def shared(n, g):
        pub, sub = io(n)
        g_pub, g_sub = set(), set()
        for m in hand[g]:
            p, s = io(m)
            g_pub |= p
            g_sub |= s
        return len(pub & g_sub) + len(sub & g_pub)

    placed = {}
    derived = {}
    for n in node_names:
        if n in group_of:
            continue
        pkg = package_of.get(n) or 'unknown package'
        homes = [g for g in order if any(package_of.get(m) == pkg for m in hand[g])]
        if len(homes) == 1:
            g, why = homes[0], f'every grouped node of {pkg} is in it'
        elif homes:
            score = {h: shared(n, h) for h in homes}
            g = max(homes, key=lambda h: (score[h], -homes.index(h)))
            tie = sum(1 for h in homes if score[h] == score[g]) > 1
            why = (f'{pkg} is spread over {", ".join(homes)}; '
                   + ('no topic decides, so the first of them' if tie and not score[g]
                      else f'tied on {score[g]} shared topic(s), so the first of them' if tie
                      else f'it shares {score[g]} topic(s) with this one'))
        else:
            g, why = pkg, f'no node of {pkg} is in GROUPS'
        (dict(groups)[g] if g in order else derived.setdefault(g, [])).append(n)
        placed[n] = (g, why)
    out = [(g, names) for g, names in groups if names] + list(derived.items())
    return out, placed
