// license:BSD-3-Clause
#pragma once

#include "util/multibyte.h"

static constexpr uint32_t APPLET_ID_OFFSET = 0x14;
static constexpr uint32_t APPLET_MIN_SIZE = APPLET_ID_OFFSET + 2 + 4; // ID and footer

static const uint32_t APPLET_MAGIC_START = 0xc0ff'eead;
static const uint32_t APPLET_MAGIC_END   = 0xcafe'feed;

class alphasmart_applet_device : public device_t, public device_image_interface
{
public:
	alphasmart_applet_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, uint32_t clock, uint32_t capacity)
		: device_t(mconfig, type, tag, owner, clock)
		, device_image_interface(mconfig, *this)
		, m_capacity(capacity)
	{ }

	// device_image_interface requirements
	virtual const char *image_interface() const noexcept override { return "alphasmart_applet"; }
	virtual const char *file_extensions() const noexcept override { return "os3kapp"; }
	virtual bool is_readable() const noexcept override { return true; }
	virtual bool is_writeable()	const noexcept override { return false; }
	virtual bool is_creatable()	const noexcept override { return false; }
	virtual bool is_reset_on_load()	const noexcept override { return true; }
	virtual const char *image_type_name() const noexcept override { return "SmartApplet"; }
	virtual const char *image_brief_type_name() const noexcept override { return "applet"; }

	bool loaded() const { return !m_data.empty(); }

	template <typename ReadWord, typename WriteWord>
	void install(uint32_t begin, uint32_t end, ReadWord read_word, WriteWord write_word, bool require_erased)
	{
		uint32_t const sz = m_data.size();
		uint8_t const *src = m_data.data();
		uint16_t const id = get_u16be(src + APPLET_ID_OFFSET);
		auto const read_flash_long = [&read_word](uint32_t offset)
		{
			return (uint32_t(read_word(offset)) << 16) | read_word(offset + 2);
		};

		bool already_installed = false;
		uint32_t offset = begin;
		while (end - offset >= 12)
		{
			if (read_flash_long(offset) != APPLET_MAGIC_START)
				break;
			uint32_t const installed_size = read_flash_long(offset + 4);
			if (installed_size < 12 || (installed_size & 1) || installed_size > end - offset)
				break;
			if (read_flash_long(offset + installed_size - 4) != APPLET_MAGIC_END)
				break;

			if (installed_size >= APPLET_MIN_SIZE && read_word(offset + APPLET_ID_OFFSET) == id)
			{
				uint32_t i = 0;
				if (installed_size == sz)
					while (i < sz && read_word(offset + i) == get_u16be(src + i))
						i += 2;

				if (i != sz)
				{
					machine().popmessage("SmartApplet ID %04X is already installed with different contents", id);
					logerror("alphasmart: applet ID %04X is already installed with different contents\n", id);
					return;
				}
				already_installed = true;
			}

			offset += installed_size;
		}

		if (already_installed)
		{
			logerror("alphasmart: identical applet ID %04X already installed\n", id);
			return;
		}

		if (sz > end - offset)
		{
			logerror("alphasmart: applet too large to fit, flash full\n");
			return;
		}

		if (require_erased)
		{
			for (uint32_t i = 0; i < sz; i += 2)
			{
				if (read_word(offset + i) != 0xffff)
				{
					machine().popmessage("SmartApplet cannot fit in erased flash");
					logerror("alphasmart: applet would overwrite flash at 0x%06X\n", offset + i);
					return;
				}
			}
		}

		for (uint32_t i = 0; i < sz; i += 2)
			write_word(offset + i, get_u16be(src + i));
		logerror("alphasmart: installed applet at flash+0x%06X size 0x%X\n", offset, sz);
	}

protected:
	virtual void device_start() override { }

	virtual std::pair<std::error_condition, std::string> call_load() override
	{
		uint64_t const len = length();
		if (len < APPLET_MIN_SIZE || len > m_capacity || (len & 1))
			return std::make_pair(image_error::INVALIDLENGTH, "Invalid applet length");

		m_data.resize(len);
		if (fread(m_data.data(), m_data.size()) != m_data.size())
		{
			m_data.clear();
			return std::make_pair(image_error::UNSPECIFIED, "Read error");
		}

		// Validate magic bytes and length
		uint32_t const sm = get_u32be(&m_data[0]);
		uint32_t const sz = get_u32be(&m_data[4]);
		uint32_t const em = get_u32be(&m_data[len - 4]);
		if (sm != APPLET_MAGIC_START || sz != len || em != APPLET_MAGIC_END)
		{
			m_data.clear();
			return std::make_pair(image_error::INVALIDIMAGE, "Invalid applet format");
		}

		return std::make_pair(std::error_condition(), std::string());
	}

	virtual void call_unload() override
	{
		m_data.clear();
	}

private:
	const uint32_t m_capacity;
	std::vector<uint8_t> m_data;
};
