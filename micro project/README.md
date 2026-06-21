# Django Backend

This workspace now includes a simple Django backend project.

## Setup

1. Create and activate a Python virtual environment:
   ```bash
   python -m venv venv
   venv\Scripts\activate
   ```
2. Install dependencies:
   ```bash
   pip install -r requirements.txt
   ```
3. Run database migrations:
   ```bash
   python manage.py migrate
   ```
4. Create a superuser (optional):
   ```bash
   python manage.py createsuperuser
   ```
5. Start the development server:
   ```bash
   python manage.py runserver
   ```

## API Endpoints

- `GET /api/items/` — list items
- `POST /api/items/` — create item
- `GET /api/items/<id>/` — view item
- `PUT /api/items/<id>/` — update item
- `DELETE /api/items/<id>/` — delete item

## Notes

- The backend uses SQLite by default and stores data in `db.sqlite3`.
- Admin is available at `/admin/`.
