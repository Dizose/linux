/* SPDX-License-Identifier: GPL-2.0-only */
/* Samsung jfvelte: the external MDM is a Qualcomm SLIMbus satellite.
 * Only proxy its own PGD. The hostless Tabla stream owns the bus slots.
 * Included by qcom-ctrl.c after the low-level, serialized TX primitive.
 */
enum jf_sat_mc {
	JF_CAP = 0, JF_REPORT = 1, JF_QUERY = 0xd, JF_REPLY = 0xe,
	JF_DEFINE = 0x20, JF_DEFINE_ACT = 0x21, JF_CONTROL = 0x23,
	JF_COMMIT = 0x24, JF_ACK = 0x25, JF_BW = 0x28,
	JF_SOURCE = 0x2c, JF_SINK = 0x2d, JF_DISCONNECT = 0x2e,
};

static int jf_tx(struct qcom_slim_ctrl *c, u8 la, u8 mt, u8 mc, u8 *p, u8 n)
{
	struct slim_val_inf msg = { .wbuf = p, .num_bytes = n };
	DEFINE_SLIM_LDEST_TXN(txn, mc, n + 4, la, &msg);

	lockdep_assert_held(&c->msg_lock);
	txn.mt = mt;
	return qcom_slim_xfer_msg(&c->ctrl, &txn);
}

/* Index zero is the modem, one the AP and two the codec. LA zero is valid. */
static int jf_index(u16 product)
{
	switch (product) {
	case 0x20: return 0;
	case 0x50: return 1;
	case 0x60: return 2;
	default: return -1;
	}
}

static int jf_user(struct qcom_slim_ctrl *c, u8 mc, u8 *data, u8 len)
{
	return jf_tx(c, c->sat.la[0][3], SLIM_MSG_MT_SRC_REFERRED_USER,
		     mc, data, len);
}

static int jf_disconnect(struct qcom_slim_ctrl *c, u8 port)
{
	struct jf_sat *s = &c->sat;
	int ret;

	if (!s->port[port])
		return 0;
	ret = jf_tx(c, s->la[0][5], SLIM_MSG_MT_CORE,
		    SLIM_MSG_MC_DISCONNECT_PORT, &port, 1);
	if (!ret)
		s->port[port] = 0;
	return ret;
}

/* Called with msg_lock held. Never allow regular capture to feed a stale
 * modem sink. Keep failed disconnects recorded for the next retry.
 */
static int jf_detach(struct qcom_slim_ctrl *c)
{
	struct jf_sat *s = &c->sat;
	int i, err, ret = 0;

	s->active = s->pending = s->defined = s->refresh = 0;
	for (i = 0; i < ARRAY_SIZE(s->port); i++) {
		err = jf_disconnect(c, i);
		if (err)
			ret = err;
	}
	s->dirty = !!ret;
	return ret;
}

static void jf_present(struct qcom_slim_ctrl *c, const struct slim_eaddr *ea, u8 la)
{
	struct jf_sat *s = &c->sat;
	int row = jf_index(ea->prod_code), idx = ea->dev_index;
	u8 cap[] = { 0xd9, 0xc5, 1, 1 };
	int ret;

	if (ea->manf_id != 0x217 || ea->instance || row < 0 ||
	    idx >= ARRAY_SIZE(s->la[0]) || la == SLIM_LA_MANAGER)
		return;

	guard(mutex)(&c->msg_lock);
	s->la[row][idx] = la;
	s->known[row] |= BIT(idx);
	if (row)
		return;
	if (idx == 5) {
		/* PGD reported present after losing its port assignments. */
		memset(s->port, 0, sizeof(s->port));
		s->dirty = false;
	}
	if (idx != 3)
		return;
	s->ready = false;
	jf_detach(c);
	ret = jf_user(c, JF_CAP, cap, sizeof(cap));
	dev_info(c->dev, "jf-sat master capability la=%u rc=%d\n", la, ret);
}

static bool jf_voice_active(struct qcom_slim_ctrl *c)
{
	static const u8 ch[] = { 134, 135, 143 };
	int i;

	lockdep_assert_held(&c->ctrl.lock);
	for (i = 0; i < ARRAY_SIZE(ch); i++) {
		struct slim_channel *p = c->ctrl.sched.ch_map[ch[i]];

		if (!p || p->state != SLIM_CH_STATE_ACTIVE ||
		    p->prot != SLIM_PROTO_ISO || p->bps != 16 ||
		    p->coeff != SLIM_COEFF_3 || p->rootexp != 2 ||
		    p->prrate != 0x83)
			return false;
	}
	return true;
}

static u8 jf_bit(u8 id);

static int jf_port(struct qcom_slim_ctrl *c, u8 mc, const u8 *b)
{
	struct jf_sat *s = &c->sat;
	u8 port = b[4] & 31, channel = b[5];
	u8 data[] = { port, channel };
	int ret;

	if (!(s->known[0] & BIT(5)) || b[3] != s->la[0][5])
		return -ENODEV;
	if (mc == JF_DISCONNECT)
		return jf_disconnect(c, port);
	if (mc == JF_SOURCE ? channel != 143 : (channel != 134 && channel != 135))
		return -EINVAL;
	if (s->dirty || !jf_voice_active(c))
		return -EBUSY;
	if (s->port[port])
		return s->port[port] == channel ? 0 : -EBUSY;
	ret = jf_tx(c, b[3], SLIM_MSG_MT_CORE,
		    mc == JF_SOURCE ? SLIM_MSG_MC_CONNECT_SOURCE :
		    SLIM_MSG_MC_CONNECT_SINK, data, sizeof(data));
	if (!ret || ret == -ETIMEDOUT)
		s->port[port] = channel;
	if (!ret)
		s->refresh |= jf_bit(channel);
	if (ret == -ETIMEDOUT)
		s->dirty = true;
	return ret;
}

/* The AP already allocated and activated these exact 48 kHz channels.
 * Only change the satellite's references. Stop forwarding to ports dropped
 * at COMMIT without modifying the AP's schedule.
 */
static u8 jf_bit(u8 id)
{
	return id == 134 ? BIT(0) : id == 135 ? BIT(1) : id == 143 ? BIT(2) : 0;
}

static int jf_group(struct qcom_slim_ctrl *c, u8 mc, const u8 *b, int len)
{
	struct jf_sat *s = &c->sat;
	u8 mask = 0, op = b[3] >> 6;
	int i, ret;

	if (mc == JF_COMMIT) {
		if (s->pending && !jf_voice_active(c))
			return -ENOTCONN;
		for (i = 0; i < ARRAY_SIZE(s->port); i++) {
			if (!(jf_bit(s->port[i]) & (s->active & ~s->pending)))
				continue;
			ret = jf_disconnect(c, i);
			if (ret)
				return ret;
		}
		/* Late PGD connections missed the initial bus schedule. The RX
		 * worker owns the satellite and both scheduler locks here.
		 * Drop msg_lock while slim_do_transfer acquires it for TX.
		 */
		if (s->pending & s->refresh) {
			u8 mask = s->pending & s->refresh;

			mutex_unlock(&c->msg_lock);
			ret = slim_mdm_refresh_locked(&c->ctrl, mask);
			mutex_lock(&c->msg_lock);
			dev_info_ratelimited(c->dev, "jf-sat replay mask=%x rc=%d\n",
					     mask, ret);
			if (ret)
				return ret;
		}
		s->refresh = 0;
		s->active = s->pending;
		return 0;
	}
	for (i = mc == JF_CONTROL ? 5 : 8; i < len; i++) {
		if (!jf_bit(b[i]))
			return -EINVAL;
		mask |= jf_bit(b[i]);
	}
	if (mc == JF_CONTROL && op) {
		if (op == 3)
			return -EINVAL;
		s->pending &= ~mask;
		if (op == 2)
			s->defined &= ~mask;
		return 0;
	}
	if (!jf_voice_active(c))
		return -ENOTCONN;
	if (mc != JF_CONTROL) {
		if (b[4] != 0x24 || b[5] != 0x20 || (b[6] & 0x7f) != 3)
			return -EINVAL;
		s->defined |= mask;
	} else if (mask & ~s->defined) {
		return -ENOENT;
	}
	if (mc != JF_DEFINE) {
		s->pending |= mask;
		s->refresh |= mask;
	}
	return 0;
}

static void jf_message(struct qcom_slim_ctrl *c, const u8 *b, u8 len, u8 mc)
{
	struct jf_sat *s = &c->sat;
	u8 resp[8] = { 0 };
	int row, ret, ack;

	guard(mutex)(&c->ctrl.sched.m_reconf);
	guard(mutex)(&c->ctrl.lock);
	guard(mutex)(&c->msg_lock);
	if (!(s->known[0] & BIT(3)) || b[2] != s->la[0][3])
		return;
	if (mc == JF_REPORT) {
		s->ready = len >= 7 && b[3] == 0xd9 && b[4] == 0xc5 &&
			   b[5] == 1 && (b[6] & 1);
		dev_info(c->dev, "jf-sat report len=%u ready=%d\n", len, s->ready);
		return;
	}
	if (!s->ready) {
		dev_warn_ratelimited(c->dev, "jf-sat early mc=%x len=%u\n", mc, len);
		return;
	}

	switch (mc) {
	case JF_QUERY:
		if (len < 10)
			return;
		resp[0] = b[3];
		row = jf_index(b[6]);
		if (row >= 0 && !b[4] && b[5] < ARRAY_SIZE(s->la[0]) &&
		    !b[7] && b[8] == 0x17 && b[9] == 2 &&
		    (s->known[row] & BIT(b[5]))) {
			memcpy(resp + 1, b + 4, 6);
			resp[7] = s->la[row][b[5]];
		}
		ret = jf_user(c, JF_REPLY, resp, sizeof(resp));
		dev_info_ratelimited(c->dev, "jf-sat query %x:%u found=%d tx=%d\n",
				     b[6], b[5], !!resp[6], ret);
		return;
	case JF_SOURCE:
	case JF_SINK:
	case JF_DISCONNECT:
		if (len < (mc == JF_DISCONNECT ? 6 : 7))
			return;
		resp[0] = b[mc == JF_DISCONNECT ? 5 : 6];
		ret = jf_port(c, mc, b);
		break;
	case JF_BW:
		if (len < 6)
			return;
		resp[0] = b[5];
		ret = (b[4] || b[3] >> 5) ? -EOPNOTSUPP : 0;
		break;
	case JF_CONTROL:
	case JF_DEFINE:
	case JF_DEFINE_ACT:
	case JF_COMMIT:
		if (len < (mc == JF_COMMIT ? 4 : mc == JF_CONTROL ? 6 : 9))
			return;
		resp[0] = b[mc == JF_COMMIT ? 3 : mc == JF_CONTROL ? 4 : 7];
		ret = jf_group(c, mc, b, len);
		break;
	default:
		dev_warn_ratelimited(c->dev, "jf-sat unknown mc=%x len=%u\n", mc, len);
		return;
	}
	resp[1] = ret ? 0 : BIT(5);
	ack = jf_user(c, JF_ACK, resp, 2);
	dev_info_ratelimited(c->dev, "jf-sat mc=%x len=%u rc=%d ack=%d active=%x\n",
			     mc, len, ret, ack, s->active);
	if (ret && len >= 6)
		dev_warn_ratelimited(c->dev, "jf-sat rejected args=%02x %02x %02x %02x last=%u live=%d\n",
				     b[3], b[4], b[5], len > 6 ? b[6] : 0,
				     b[len - 1], jf_voice_active(c));
}
